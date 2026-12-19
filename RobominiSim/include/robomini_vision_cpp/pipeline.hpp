// 一次"帧 -> 云台指令"的完整流水线（detector + solver + geometry + tracker）。
// 不含任何 ROS 代码，可用合成图像离线跑通（tools/synth_verify）。
#pragma once

#include <array>
#include <optional>
#include <string>

#include <opencv2/core.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/detector.hpp"
#include "robomini_vision_cpp/geometry.hpp"
#include "robomini_vision_cpp/solver.hpp"
#include "robomini_vision_cpp/tracker.hpp"

namespace robomini_vision {

struct GimbalState {
  double yaw{0.0};
  double pitch{0.0};
  double yaw_rate{0.0};
  double pitch_rate{0.0};
  double bullet_speed{12.0};
  std::array<double, 4> quat{{1.0, 0.0, 0.0, 0.0}};
  bool has_quat{false};
  double stamp{0.0};
};

struct AimCommand {
  int mode{0};  // 0 不动 / 1 对准不开火 / 2 对准并开火
  double yaw{0.0};
  double pitch{0.0};
  double yaw_vel{0.0};
  double pitch_vel{0.0};
  double yaw_acc{0.0};
  double pitch_acc{0.0};
  bool locked{false};
  double distance{0.0};
  std::string reason;
};

struct FrameReport {
  DetectResult detect;
  std::optional<PoseResult> pose;
  std::string pnp_reason;  // PnP 失败时的原因（成功为空）
  std::optional<AimSolution> solution;
  std::optional<Prediction> prediction;
  AimCommand command;
};

class AimPipeline {
 public:
  explicit AimPipeline(const AimParams& params);

  void update_intrinsics(const cv::Mat& k, const cv::Mat& dist, int width, int height);
  FrameReport process(const cv::Mat& frame_bgr, double stamp, const GimbalState& gimbal,
                      int mode_override = -1);

  const AimParams& params() const { return params_; }
  const CameraIntrinsics& intrinsics() const { return intrinsics_; }

 private:
  AimParams params_;
  RuneDetector detector_;
  AimTracker tracker_;
  CameraIntrinsics intrinsics_;
  int lost_count_{0};
  bool searching_{false};
  int fire_confirm_{0};
  int fire_sent_{0};
  bool has_fire_anchor_{false};
  double fire_anchor_yaw_{0.0};
  double fire_anchor_pitch_{0.0};
};

}  // namespace robomini_vision
