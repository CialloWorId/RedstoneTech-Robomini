#include "robomini_vision_cpp/pipeline.hpp"

#include <algorithm>
#include <string>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <vector>

namespace robomini_vision {

AimPipeline::AimPipeline(const AimParams& params)
    : params_(params), detector_(params), tracker_(params.solve) {
  intrinsics_ = CameraIntrinsics::from_params(params_.camera);
}

void AimPipeline::update_intrinsics(const cv::Mat& k, const cv::Mat& dist, int width, int height) {
  if (!params_.camera.use_camera_info) return;
  if (k.rows != 3 || k.cols != 3) return;
  if (k.at<double>(0, 0) <= 0.0 || k.at<double>(1, 1) <= 0.0) return;
  intrinsics_.k = k.clone();
  intrinsics_.dist = dist.clone();
  intrinsics_.width = width;
  intrinsics_.height = height;
}

FrameReport AimPipeline::process(const cv::Mat& frame_bgr, double stamp, const GimbalState& gimbal,
                                 int mode_override) {
  const int base_mode = (mode_override < 0) ? params_.control_mode_default : mode_override;
  FrameReport report;
  report.detect = detector_.detect(frame_bgr);

  const Plate* plate = report.detect.pending();
  if (plate == nullptr) {
    tracker_.miss();
    fire_confirm_ = 0;
    ++lost_count_;

    // 丢目标搜索：云台停在旧俯仰角时，圆环上位置差异较大的靶会落到画面外，
    // 单靠 mode=0 冻结就会永久卡死（比赛里打空一枪后很常见）。
    const SearchParams& s = params_.search;
    if (s.enable && lost_count_ >= std::max(1, s.lost_frames_to_search)) {
      searching_ = true;
      const double period = std::max(0.5, s.period_s);
      const double phase = 2.0 * M_PI * stamp / period;
      report.command.mode = 1;  // 只动云台，不开火
      report.command.yaw = s.yaw_center + s.yaw_amplitude * std::sin(phase);
      report.command.pitch = s.pitch;
      report.command.yaw_vel = s.yaw_amplitude * 2.0 * M_PI / period * std::cos(phase);
      report.command.pitch_vel = 0.0;
      report.command.locked = false;
      report.command.reason = "搜索中（丢目标 " + std::to_string(lost_count_) + " 帧）";
      return report;
    }

    report.command.mode = 0;
    report.command.reason = "未找到待激活靶";
    return report;
  }
  lost_count_ = 0;
  if (searching_) {
    searching_ = false;
    tracker_.reset();  // 重新捕获后从头估计角速度
  }

  PnpDiag diag;
  const auto pose = solve_plate_pose(plate->ordered, params_, intrinsics_, &diag);
  report.pose = pose;
  report.pnp_reason = diag.reason;
  if (!pose.has_value()) {
    tracker_.miss();
    fire_confirm_ = 0;
    report.command.mode = 0;
    report.command.reason =
        diag.reason.empty() ? "PnP 解算失败" : ("PnP 失败：" + diag.reason);
    return report;
  }

  // 相机系 -> pitch_link 系
  const Vec3 center_cv(pose->tvec.at<double>(0), pose->tvec.at<double>(1),
                       pose->tvec.at<double>(2));
  const Vec3 p_pitch = cv_to_pitch(center_cv, params_.mount);
  const AimSolution solution = solve_aim(p_pitch, gimbal.yaw, gimbal.pitch, params_,
                                        gimbal.bullet_speed);
  report.solution = solution;

  AimState state;
  state.yaw = solution.yaw;
  state.pitch = solution.pitch;
  state.stamp = stamp;
  state.distance = solution.distance;
  state.feasible = solution.feasible;
  tracker_.update(state);

  if (!solution.feasible) {
    fire_confirm_ = 0;
    report.command.mode = 0;
    report.command.reason = solution.reason;
    return report;
  }

  const auto prediction = tracker_.predict(stamp);
  report.prediction = prediction;
  if (!prediction.has_value()) {
    report.command.mode = 0;
    report.command.reason = "等待首帧解算";
    return report;
  }

  const bool locked = prediction->locked;
  const bool aligned = angle_error(prediction->yaw, prediction->pitch, gimbal.yaw, gimbal.pitch) <=
                       params_.fire_tolerance;
  fire_confirm_ = (locked && aligned) ? fire_confirm_ + 1 : 0;
  const bool ready = fire_confirm_ >= std::max(1, params_.fire_confirm_frames);

  // 换靶检测：瞄准角跳变超过阈值 -> 视为新目标，重新授权开火
  if (has_fire_anchor_) {
    const double jump = angle_error(prediction->yaw, prediction->pitch, fire_anchor_yaw_,
                                    fire_anchor_pitch_);
    if (jump > params_.fire_rearm_angle) {
      fire_sent_ = 0;
      has_fire_anchor_ = false;
    }
  }

  const bool quota_ok = params_.fire_shots <= 0 || fire_sent_ < params_.fire_shots;
  const bool fire = ready && quota_ok;
  if (fire) {
    ++fire_sent_;
    fire_anchor_yaw_ = prediction->yaw;
    fire_anchor_pitch_ = prediction->pitch;
    has_fire_anchor_ = true;
  }

  int mode_out = 0;
  if (base_mode >= 2 && fire) {
    mode_out = 2;
  } else if (base_mode >= 1) {
    mode_out = 1;
  }

  report.command.mode = mode_out;
  report.command.yaw = prediction->yaw;
  report.command.pitch = prediction->pitch;
  report.command.yaw_vel = prediction->yaw_rate;
  report.command.pitch_vel = prediction->pitch_rate;
  report.command.yaw_acc = 0.0;
  report.command.pitch_acc = 0.0;
  report.command.locked = locked;
  report.command.distance = solution.distance;
  if (!locked) {
    report.command.reason = "锁定中";
  } else if (params_.fire_shots > 0 && fire_sent_ >= params_.fire_shots) {
    report.command.reason = "已发 " + std::to_string(fire_sent_) + "/" +
                            std::to_string(params_.fire_shots) + " 发，等待换靶";
  }
  return report;
}

}  // namespace robomini_vision
