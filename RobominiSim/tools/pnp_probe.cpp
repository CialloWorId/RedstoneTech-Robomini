// PnP 探针：把一次解算的**全部中间量**打出来，用于定位"检测正常但 PnP 失败"。
//
// 用法：
//   ros2 run robomini_vision_cpp pnp_probe
//   ros2 run robomini_vision_cpp pnp_probe /tmp/probe_images   # 同时存图
//
// 输出包含：4 个检测点、每种求解策略的尝试结果（含反序）、最终选中的位姿、
// 重投影误差、以及失败时的具体原因。
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/detector.hpp"
#include "robomini_vision_cpp/geometry.hpp"
#include "robomini_vision_cpp/solver.hpp"
#include "synth_scene.hpp"

using namespace robomini_vision;

int main(int argc, char** argv) {
  const std::string save_dir = (argc > 1) ? argv[1] : "";
  AimParams params;

  const std::vector<std::string> states{"active", "active", "pending", "active", "off"};
  int pending_index = 2;
  for (size_t i = 0; i < states.size(); ++i) {
    if (states[i] == "pending") pending_index = static_cast<int>(i);
  }
  const double theta = synth::target_angles_deg()[pending_index] * M_PI / 180.0;

  std::printf("=== 场景 ===\n");
  std::printf("  云台 (yaw=%.4f, pitch=%.4f), 机关轴心世界 (0, %.2f, %.2f)\n",
              synth::kGimbalYaw, synth::gimbal_pitch0(), synth::kHubY, synth::kHubZ);
  std::printf("  pending 靶极角 %.1f deg, 靶心世界=(%.4f, %.4f, %.4f)\n",
              synth::target_angles_deg()[pending_index], synth::plate_center_world(theta).x,
              synth::plate_center_world(theta).y, synth::plate_center_world(theta).z);

  const cv::Mat frame = synth::render_scene(params, states);
  RuneDetector detector(params);
  const DetectResult detect = detector.detect(frame);
  std::printf("\n=== 检测 ===\n  簇数 %zu, pending=%s\n", detect.plates.size(),
              detect.found() ? "yes" : "no");
  if (!detect.found()) {
    std::printf("  ❌ 没有检测到 pending 靶，PnP 无从谈起（先排查检测，见 TUTORIAL_CPP.md 第 12 节）\n");
    return 1;
  }
  const Plate& plate = *detect.pending();
  std::printf("  pending: 灯条数 %zu, 中心 (%.2f, %.2f), 共圆相对标准差 %.4f\n",
              plate.blobs.size(), plate.cx, plate.cy, plate.radial_rtol);

  const Vec3 truth_pitch = world_to_pitch_pose(synth::plate_center_world(theta), synth::kGimbalYaw,
                                               synth::gimbal_pitch0());
  const cv::Point2d truth_px = synth::project(truth_pitch, params);
  std::printf("  真值靶心投影像素: (%.2f, %.2f)\n", truth_px.x, truth_px.y);

  std::printf("\n=== 送进 PnP 的 4 个点（按绕质心极角排序）===\n");
  for (size_t i = 0; i < plate.ordered.size(); ++i) {
    std::printf("  [%zu] (%10.3f, %10.3f)  相对真值 %+8.3f px\n", i, plate.ordered[i].first,
                plate.ordered[i].second,
                std::hypot(plate.ordered[i].first - truth_px.x,
                           plate.ordered[i].second - truth_px.y));
  }
  std::printf("  模型点半对角线 a = %.4f m（4 点应构成该正方形）\n", params.target.bar_half_diag);

  const CameraIntrinsics intr = CameraIntrinsics::from_params(params.camera);
  std::printf("\n=== 相机内参 ===\n  fx=%.3f fy=%.3f cx=%.3f cy=%.3f dist=[", intr.k.at<double>(0, 0),
              intr.k.at<double>(1, 1), intr.k.at<double>(0, 2), intr.k.at<double>(1, 2));
  for (int i = 0; i < intr.dist.cols; ++i) {
    std::printf("%s%.4f", i ? ", " : "", intr.dist.at<double>(0, i));
  }
  std::printf("]\n");

  PnpDiag diag;
  const auto pose = solve_plate_pose(plate.ordered, params, intr, &diag);
  std::printf("\n=== 各策略尝试（%d 次） ===\n", diag.attempts);
  for (const auto& line : diag.trace) std::printf("  %s\n", line.c_str());

  std::printf("\n=== 结果 ===\n");
  if (!pose.has_value()) {
    std::printf("  ❌ 失败：%s\n", diag.reason.c_str());
    std::printf("  上限 max_reproj_err = %.2f px（可在 yaml 的 solve.max_reproj_err 放宽）\n",
                params.solve.max_reproj_err);
  } else {
    std::printf("  ✅ 成功：策略 #%d%s, 重投影 %.4f px, 距离 %.4f m\n", diag.best_strategy,
                diag.best_reversed ? "（反序）" : "", pose->reproj_err, pose->distance);
    std::printf("  tvec = (%.4f, %.4f, %.4f)\n", pose->tvec.at<double>(0),
                pose->tvec.at<double>(1), pose->tvec.at<double>(2));
    const Vec3 p_pitch = cv_to_pitch(Vec3(pose->tvec.at<double>(0), pose->tvec.at<double>(1),
                                          pose->tvec.at<double>(2)),
                                     params.mount);
    const AimSolution sol = solve_aim(p_pitch, synth::kGimbalYaw, synth::gimbal_pitch0(), params,
                                      synth::kBulletSpeed);
    std::printf("  解算 yaw=%.4f rad (%.2f deg), pitch=%.4f rad (%.2f deg), 距离 %.3f m\n", sol.yaw,
                sol.yaw * 180.0 / M_PI, sol.pitch, sol.pitch * 180.0 / M_PI, sol.distance);
    const double miss = synth::closest_approach(sol.yaw, sol.pitch, synth::plate_center_world(theta), params);
    std::printf("  按此角度发射的最近点偏差 %.3f mm\n", miss * 1000.0);
  }

  if (!save_dir.empty()) {
    system(("mkdir -p '" + save_dir + "'").c_str());
    cv::imwrite(save_dir + "/probe_frame.png", frame);
    cv::Mat annotated = frame.clone();
    for (size_t i = 0; i < plate.ordered.size(); ++i) {
      cv::circle(annotated,
                 cv::Point(cvRound(plate.ordered[i].first), cvRound(plate.ordered[i].second)), 4,
                 cv::Scalar(0, 255, 255), -1);
      cv::putText(annotated, std::to_string(i),
                  cv::Point(cvRound(plate.ordered[i].first) + 6,
                            cvRound(plate.ordered[i].second) - 6),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 255), 1);
    }
    cv::imwrite(save_dir + "/probe_annotated.png", annotated);
    std::printf("\n图已存到 %s/\n", save_dir.c_str());
  }
  return pose.has_value() ? 0 : 1;
}
