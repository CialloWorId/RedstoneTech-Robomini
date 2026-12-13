// 合成场景（自测用）：按 robomini_sim 的 SDF 真实尺寸把靶板灯条投影成图像。
// 供 synth_verify.cpp 与 pnp_probe.cpp 共用，避免两处常数漂移。
#pragma once

#include <cmath>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/geometry.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace synth {

// ---- 场景真值（来自 assets/models/energy_rune/model.sdf 与 launcher/model.sdf）
constexpr double kRuneRadius = 0.35;     // 靶心到机关轴心
constexpr double kPlateYOffset = -0.116;  // 靶面相对轴心平面的 Y 偏移
constexpr double kBarHalfDiag = 0.0475;  // 灯条中心到靶心
constexpr double kBarLong = 0.041;       // 灯条长
constexpr double kBarWide = 0.020;       // 灯条宽
constexpr double kCamZ = 0.185 + 0.075;  // 相机高度（pitch_link 原点 + 相机偏置）
constexpr double kHubY = 3.0;            // 机关轴心 Y（世界）
constexpr double kHubZ = 0.95;           // 机关轴心 Z（世界）
constexpr double kGimbalYaw = 0.0;
constexpr double kBulletSpeed = 12.0;
const cv::Scalar kTeamBgr(255, 64, 0);   // 蓝色灯条 BGR

inline const double* target_angles_deg() {
  static const double kAngles[5] = {-121.504, -49.504, 22.496, 94.496, 166.496};
  return kAngles;
}

inline double gimbal_pitch0() {
  return std::atan2(kHubZ - kCamZ, kHubY - 0.036);
}

inline cv::Point2d project(const robomini_vision::Vec3& p_pitch,
                           const robomini_vision::AimParams& params) {
  const robomini_vision::Vec3 p_cv = robomini_vision::pitch_to_cv(p_pitch, params.mount);
  if (p_cv.z <= 1e-6) return cv::Point2d(-1e9, -1e9);
  return cv::Point2d(params.camera.fx * p_cv.x / p_cv.z + params.camera.cx,
                     params.camera.fy * p_cv.y / p_cv.z + params.camera.cy);
}

inline void plate_axes(double theta, robomini_vision::Vec3& u, robomini_vision::Vec3& v) {
  u = robomini_vision::Vec3(std::cos(theta), 0.0, std::sin(theta));
  v = robomini_vision::Vec3(std::sin(theta), 0.0, -std::cos(theta));
}

inline robomini_vision::Vec3 plate_center_world(double theta) {
  return robomini_vision::Vec3(kRuneRadius * std::cos(theta), kHubY + kPlateYOffset,
                               kHubZ + kRuneRadius * std::sin(theta));
}

struct BarSpec {
  robomini_vision::Vec3 center;
  robomini_vision::Vec3 long_dir;
  robomini_vision::Vec3 wide_dir;
};

inline std::vector<BarSpec> bars_world(double theta, const std::string& state) {
  using robomini_vision::Vec3;
  std::vector<BarSpec> out;
  const Vec3 center = plate_center_world(theta);
  Vec3 u;
  Vec3 v;
  plate_axes(theta, u, v);
  if (state == "pending") {
    out.push_back({center + u * kBarHalfDiag, u, v});
    out.push_back({center - u * kBarHalfDiag, u, v});
  }
  if (state == "pending" || state == "active") {
    out.push_back({center + v * kBarHalfDiag, v, u});
    out.push_back({center - v * kBarHalfDiag, v, u});
  }
  return out;
}

// states[i] 与 target_angles_deg()[i] 一一对应；"off" 不画
inline cv::Mat render_scene(const robomini_vision::AimParams& params,
                            const std::vector<std::string>& states, double hub_angle = 0.0,
                            double yaw = kGimbalYaw, double pitch = NAN) {
  using robomini_vision::Vec3;
  using robomini_vision::pitch_to_cv;
  using robomini_vision::world_to_pitch_pose;
  const double pitch_use = std::isnan(pitch) ? gimbal_pitch0() : pitch;
  cv::Mat frame(params.camera.height, params.camera.width, CV_8UC3, cv::Scalar(18, 18, 18));
  const double* angles = target_angles_deg();
  for (size_t i = 0; i < states.size() && i < 5; ++i) {
    if (states[i] == "off") continue;
    const double theta = angles[i] * M_PI / 180.0 - hub_angle;
    for (const auto& bar : bars_world(theta, states[i])) {
      const Vec3 p_pitch = world_to_pitch_pose(bar.center, yaw, pitch_use);
      const cv::Point2d center_px = project(p_pitch, params);
      const double eps = 1e-3;
      const cv::Point2d lp =
          project(world_to_pitch_pose(bar.center + bar.long_dir * eps, yaw, pitch_use), params);
      const cv::Point2d wp =
          project(world_to_pitch_pose(bar.center + bar.wide_dir * eps, yaw, pitch_use), params);
      const cv::Point2d d_long = (lp - center_px) / eps;
      const cv::Point2d d_wide = (wp - center_px) / eps;
      if (cv::norm(d_long) < 1e-9 || cv::norm(d_wide) < 1e-9) continue;
      const cv::Point2d half_long = d_long * (0.5 * kBarLong);
      const cv::Point2d half_wide = d_wide * (0.5 * kBarWide);
      const cv::Point2d pts[4] = {center_px + half_long + half_wide,
                                  center_px - half_long + half_wide,
                                  center_px - half_long - half_wide,
                                  center_px + half_long - half_wide};
      std::vector<cv::Point> poly;
      for (const auto& p : pts) poly.emplace_back(cvRound(p.x), cvRound(p.y));
      cv::fillConvexPoly(frame, poly, kTeamBgr);
    }
  }
  return frame;
}

// 从枪口以 (yaw, pitch) 发射，返回与目标点的最近距离（无阻力，校验弹道用）
inline double closest_approach(double yaw, double pitch, const robomini_vision::Vec3& target,
                               const robomini_vision::AimParams& params) {
  using robomini_vision::Vec3;
  using robomini_vision::rot_x;
  using robomini_vision::rot_z;
  const robomini_vision::Mat3 rot = rot_z(yaw) * rot_x(pitch);
  const Vec3 muzzle(params.mount.muzzle_pos[0], params.mount.muzzle_pos[1],
                    params.mount.muzzle_pos[2]);
  Vec3 pos = rot * muzzle;
  Vec3 vel = rot * Vec3(0.0, kBulletSpeed, 0.0);
  const double dt = 1e-4;
  double best = robomini_vision::norm(pos - target);
  for (int i = 0; i < 40000; ++i) {
    vel = vel + Vec3(0.0, 0.0, -params.ballistic.gravity) * dt;
    pos = pos + vel * dt;
    const double dist = robomini_vision::norm(pos - target);
    if (dist < best) best = dist;
    if (pos.z < -1.0) break;
  }
  return best;
}

}  // namespace synth
