// 合成图像端到端自测（不需要 ROS，需要 OpenCV）。
//
// 校验：灯条投影几何 -> 检测/灯态判别 -> PnP -> 转角解算 -> 弹道闭环 -> 旋转目标跟踪
//
// 用法：
//   ros2 run robomini_vision_cpp synth_verify
//   ros2 run robomini_vision_cpp synth_verify /tmp/rune_synth    # 同时存图
// 退出码 0 表示全部通过。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/detector.hpp"
#include "robomini_vision_cpp/geometry.hpp"
#include "robomini_vision_cpp/pipeline.hpp"
#include "robomini_vision_cpp/render.hpp"
#include "robomini_vision_cpp/solver.hpp"
#include "synth_scene.hpp"

using namespace robomini_vision;

namespace {
int g_failures = 0;

void check(const std::string& name, bool ok, const std::string& detail = "") {
  std::printf("[%s] %s%s\n", ok ? "PASS" : "FAIL", name.c_str(),
              detail.empty() ? "" : (" — " + detail).c_str());
  if (!ok) ++g_failures;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string save_dir = (argc > 1) ? argv[1] : "";
  AimParams params;

  // ---------------------------------------------------------- 静态场景
  const std::vector<std::string> states{"active", "active", "pending", "active", "off"};
  int pending_index = 0;
  for (size_t i = 0; i < states.size(); ++i) {
    if (states[i] == "pending") pending_index = static_cast<int>(i);
  }
  const double theta = synth::target_angles_deg()[pending_index] * M_PI / 180.0;
  const cv::Mat frame = synth::render_scene(params, states);

  RuneDetector detector(params);
  const DetectResult detect = detector.detect(frame);

  int lit = 0;
  for (const auto& s : states) lit += (s != "off") ? 1 : 0;
  check("检测：亮着的 " + std::to_string(lit) + " 个靶板全部检出（off 不误检）",
        static_cast<int>(detect.plates.size()) == lit,
        "实际 " + std::to_string(detect.plates.size()) + " 个簇");

  int pending_count = 0;
  int active_count = 0;
  for (const auto& p : detect.plates) {
    if (p.state == kLightPending) ++pending_count;
    if (p.state == kLightActive) ++active_count;
  }
  int expect_active = 0;
  for (const auto& s : states) expect_active += (s == "active") ? 1 : 0;
  check("灯态：pending 恰好 1 个", pending_count == 1,
        "pending=" + std::to_string(pending_count));
  check("灯态：active 恰好 " + std::to_string(expect_active) + " 个",
        active_count == expect_active, "active=" + std::to_string(active_count));

  if (detect.pending() != nullptr) {
    const Vec3 truth_pitch =
        world_to_pitch_pose(synth::plate_center_world(theta), synth::kGimbalYaw, synth::gimbal_pitch0());
    const cv::Point2d truth_px = synth::project(truth_pitch, params);
    const double err =
        std::hypot(detect.pending()->cx - truth_px.x, detect.pending()->cy - truth_px.y);
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f px", err);
    check("检测：待激活靶中心像素误差 < 2 px", err < 2.0, buf);
  }

  // ------------------------------------------------- PnP + 转角 + 弹道闭环
  if (detect.pending() != nullptr) {
    const CameraIntrinsics intr = CameraIntrinsics::from_params(params.camera);
    PnpDiag diag;
    const auto pose = solve_plate_pose(detect.pending()->ordered, params, intr, &diag);
    std::string detail = "None";
    if (pose.has_value()) {
      char buf[96];
      std::snprintf(buf, sizeof(buf), "dist=%.4f m, 重投影 %.4f px", pose->distance,
                    pose->reproj_err);
      detail = buf;
    } else {
      detail = diag.reason;
    }
    check("PnP：解算成功", pose.has_value(), detail);
    if (!pose.has_value()) {
      std::printf("      ── 诊断：%d 次尝试 ──\n", diag.attempts);
      for (const auto& line : diag.trace) std::printf("      %s\n", line.c_str());
      std::printf("      提示：改 yaml 的 solve.max_reproj_err 可放宽门限；\n");
      std::printf("            单独排查请运行： ros2 run robomini_vision_cpp pnp_probe\n");
    }

    if (pose.has_value()) {
      const Vec3 truth_center = synth::plate_center_world(theta);
      const Vec3 truth_pitch_pt =
          world_to_pitch_pose(truth_center, synth::kGimbalYaw, synth::gimbal_pitch0());
      const AimSolution truth =
          solve_aim(truth_pitch_pt, synth::kGimbalYaw, synth::gimbal_pitch0(), params,
                    synth::kBulletSpeed);

      const Vec3 center_cv(pose->tvec.at<double>(0), pose->tvec.at<double>(1),
                           pose->tvec.at<double>(2));
      const Vec3 p_pitch = cv_to_pitch(center_cv, params.mount);
      const AimSolution sol =
          solve_aim(p_pitch, synth::kGimbalYaw, synth::gimbal_pitch0(), params, synth::kBulletSpeed);

      char buf[128];
      const double dyaw = std::abs((sol.yaw - truth.yaw) * 180.0 / M_PI);
      const double dpitch = std::abs((sol.pitch - truth.pitch) * 180.0 / M_PI);
      const double ddist = std::abs(sol.distance - truth.distance);
      std::snprintf(buf, sizeof(buf), "Δ=%.3f°", dyaw);
      check("解算：yaw 误差 < 0.3°", dyaw < 0.3, buf);
      std::snprintf(buf, sizeof(buf), "Δ=%.3f°", dpitch);
      check("解算：pitch 误差 < 0.3°", dpitch < 0.3, buf);
      // 共面四点的深度是病态量：dz/dpx = z²/(f·a)。3 m、f=1108、a=0.0475 m 时
      // 每个像素量化误差 ⇒ 约 17 cm 深度误差，因此 1~3 cm 的偏差属物理必然；
      // 真正决定命中与否的是角度（见下面两项，误差 < 0.05°）。
      const double depth_per_px =
          truth.distance * truth.distance / (params.camera.fx * params.target.bar_half_diag);
      std::snprintf(buf, sizeof(buf), "Δ=%.2f cm（灵敏度 %.2f m/px）", ddist * 100.0,
                    depth_per_px);
      check("解算：距离误差 < 4 cm（共面四点的深度精度上限）", ddist < 0.04, buf);

      const double miss = synth::closest_approach(sol.yaw, sol.pitch, truth_center, params);
      std::snprintf(buf, sizeof(buf), "最近点 %.2f mm", miss * 1000.0);
      check("弹道：按解算角度发射，脱靶 < 5 mm", miss < 0.005, buf);
    }
  }

  // ------------------------------------------------------------ 整条流水线
  {
    AimPipeline pipeline(params);
    GimbalState gimbal;
    gimbal.yaw = synth::kGimbalYaw;
    gimbal.pitch = synth::gimbal_pitch0();
    gimbal.bullet_speed = synth::kBulletSpeed;
    FrameReport report;
    for (int k = 0; k < 6; ++k) report = pipeline.process(frame, k * 0.016, gimbal, 1);
    check("流水线：lock 成功并给出 mode=1",
          report.command.mode == 1 && report.command.locked,
          "mode=" + std::to_string(report.command.mode) + " " + report.command.reason);
  }

  // -------------------------------------------------------- 只有 active
  {
    const cv::Mat frame_active =
        synth::render_scene(params, {"active", "active", "active", "active", "active"});
    const DetectResult det = detector.detect(frame_active);
    check("灯态：只有 active 时不会误报 pending", det.pending() == nullptr,
          "plates=" + std::to_string(det.plates.size()));
  }

  // ------------------------------------------------------------ 空画面
  {
    const cv::Mat empty(params.camera.height, params.camera.width, CV_8UC3, cv::Scalar(0, 0, 0));
    check("检测：空画面零误检", detector.detect(empty).plates.empty());
  }

  // -------------------------------------------------- 旋转目标 + 提前量
  {
    const double omega = 2.0;
    AimPipeline pipeline(params);
    GimbalState gimbal;
    gimbal.yaw = synth::kGimbalYaw;
    gimbal.pitch = synth::gimbal_pitch0();
    gimbal.bullet_speed = synth::kBulletSpeed;

    double last_t = 0.0;
    Prediction last_pred;
    bool have_pred = false;
    const double fps = 60.0;
    for (int k = 0; k < static_cast<int>(fps); ++k) {
      const double tsec = k / fps;
      const cv::Mat frame_k = synth::render_scene(params, states, omega * tsec);
      const FrameReport rep = pipeline.process(frame_k, tsec, gimbal, 1);
      if (rep.prediction.has_value()) {
        last_pred = *rep.prediction;
        have_pred = true;
        last_t = tsec;
      }
    }
    if (have_pred) {
      const double dt = 0.01;
      const double theta_now =
          synth::target_angles_deg()[pending_index] * M_PI / 180.0 - omega * last_t;
      const double theta_next =
          synth::target_angles_deg()[pending_index] * M_PI / 180.0 - omega * (last_t + dt);
      const AimSolution aim_now =
          solve_aim(world_to_pitch_pose(synth::plate_center_world(theta_now), synth::kGimbalYaw,
                                       synth::gimbal_pitch0()),
                    synth::kGimbalYaw, synth::gimbal_pitch0(), params, synth::kBulletSpeed);
      const AimSolution aim_next =
          solve_aim(world_to_pitch_pose(synth::plate_center_world(theta_next), synth::kGimbalYaw,
                                       synth::gimbal_pitch0()),
                    synth::kGimbalYaw, synth::gimbal_pitch0(), params, synth::kBulletSpeed);
      const double truth_yaw_rate = (aim_next.yaw - aim_now.yaw) / dt;
      const double truth_pitch_rate = (aim_next.pitch - aim_now.pitch) / dt;
      const double rate_err = std::max(std::abs(last_pred.yaw_rate - truth_yaw_rate),
                                       std::abs(last_pred.pitch_rate - truth_pitch_rate));
      char buf[160];
      std::snprintf(buf, sizeof(buf), "yaw %+.3f vs 真值 %+.3f, pitch %+.3f vs %+.3f rad/s",
                    last_pred.yaw_rate, truth_yaw_rate, last_pred.pitch_rate, truth_pitch_rate);
      check("跟踪：角速度估计跟随真值", rate_err < 0.05, buf);

      const double lead = params.solve.latency_s;
      const double theta_lead =
          synth::target_angles_deg()[pending_index] * M_PI / 180.0 - omega * (last_t + lead);
      const AimSolution truth_cmd =
          solve_aim(world_to_pitch_pose(synth::plate_center_world(theta_lead), synth::kGimbalYaw,
                                       synth::gimbal_pitch0()),
                    synth::kGimbalYaw, synth::gimbal_pitch0(), params, synth::kBulletSpeed);
      const double cmd_err =
          angle_error(last_pred.yaw, last_pred.pitch, truth_cmd.yaw, truth_cmd.pitch) * 180.0 / M_PI;
      std::snprintf(buf, sizeof(buf), "偏差 %.3f°（latency=%.0f ms）", cmd_err, lead * 1000.0);
      check("跟踪：提前量命中 t+latency 的真值", cmd_err < 1.0, buf);
    } else {
      check("跟踪：旋转目标能持续解算", false, "没有有效解算帧（多半是 PnP 全失败）");
    }
  }

  // ---------------------------------------------------------------- 存图
  if (!save_dir.empty()) {
    system(("mkdir -p '" + save_dir + "'").c_str());
    cv::imwrite(save_dir + "/frame_raw.png", frame);
    AimPipeline pipeline(params);
    GimbalState gimbal;
    gimbal.yaw = synth::kGimbalYaw;
    gimbal.pitch = synth::gimbal_pitch0();
    gimbal.bullet_speed = synth::kBulletSpeed;
    FrameReport report;
    for (int k = 0; k < 6; ++k) report = pipeline.process(frame, k * 0.016, gimbal, 1);
    cv::imwrite(save_dir + "/frame_annotated.png", draw_frame_report(frame, report, params, 59.6));
    std::printf("合成图已存到 %s/\n", save_dir.c_str());
  }

  std::printf("\n");
  if (g_failures == 0) {
    std::printf("✅ 全部通过\n");
    return 0;
  }
  std::printf("❌ %d 项未通过\n", g_failures);
  return 1;
}
