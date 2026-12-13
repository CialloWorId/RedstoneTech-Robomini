// 几何/弹道/转角解算单元测试（gtest；colcon test 会跑）
#include <cmath>
#include <array>
#include <gtest/gtest.h>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/geometry.hpp"

using namespace robomini_vision;

namespace {
constexpr double kDeg = M_PI / 180.0;
}

TEST(Geometry, CameraFrameRoundTrip) {
  AimParams p;
  const Vec3 p_cv(0.05, -0.02, 3.0);
  const Vec3 back = pitch_to_cv(cv_to_pitch(p_cv, p.mount), p.mount);
  EXPECT_NEAR(back.x, p_cv.x, 1e-12);
  EXPECT_NEAR(back.y, p_cv.y, 1e-12);
  EXPECT_NEAR(back.z, p_cv.z, 1e-12);

  // 光学轴 +Z(相机) 必须落到 +Y(枪管)
  const Vec3 ahead = cv_to_pitch(Vec3(0.0, 0.0, 1.0), p.mount);
  const Vec3 dir = ahead - Vec3(p.mount.cam_pos[0], p.mount.cam_pos[1], p.mount.cam_pos[2]);
  EXPECT_GT(dir.y / norm(dir), 0.999);
}

TEST(Geometry, WorldPoseRoundTrip) {
  AimParams p;
  const Vec3 pt(1.2, -0.7, 0.4);
  for (double yaw = -1.2; yaw <= 1.2; yaw += 0.4) {
    for (double pitch = -0.15; pitch <= 0.7; pitch += 0.2) {
      const Vec3 back = world_to_pitch_pose(pitch_pose_to_world(pt, yaw, pitch), yaw, pitch);
      EXPECT_NEAR(back.x, pt.x, 1e-12);
      EXPECT_NEAR(back.y, pt.y, 1e-12);
      EXPECT_NEAR(back.z, pt.z, 1e-12);
    }
  }
}

TEST(Geometry, QuatMatchesYawPitch) {
  const double yaw = 0.4;
  const double pitch = 0.25;
  const double c1 = std::cos(yaw / 2), s1 = std::sin(yaw / 2);
  const double c2 = std::cos(pitch / 2), s2 = std::sin(pitch / 2);
  // q = qz * qx
  const std::array<double, 4> q{{c1 * c2, c1 * s2, s1 * s2, s1 * c2}};
  const Mat3 m = quat_wxyz_to_matrix(q);
  const Mat3 ref = rot_z(yaw) * rot_x(pitch);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) EXPECT_NEAR(m.m[i][j], ref.m[i][j], 1e-12);
  }
}

TEST(Geometry, BallisticVacuumMatchesAnalytic) {
  AimParams p;
  const auto elev = ballistic_elevation(3.0, 0.7, 12.0, p.ballistic);
  ASSERT_TRUE(elev.has_value());
  EXPECT_NEAR(*elev, 0.334792244, 1e-9);

  // 超出射程必须报不可行
  EXPECT_FALSE(ballistic_elevation(2.0 * 144.0 / p.ballistic.gravity, 0.0, 12.0, p.ballistic).has_value());
}

TEST(Geometry, BallisticDragUnreachable) {
  AimParams p;
  p.ballistic.drag_k = 0.30;
  // 阻力下 4 m 处最高只能到 ~0.35 m，要打到 0.5 m 必须判不可行
  EXPECT_FALSE(ballistic_elevation(4.0, 0.5, 12.0, p.ballistic).has_value());
  EXPECT_TRUE(ballistic_elevation(4.0, 0.2, 12.0, p.ballistic).has_value());
}

TEST(Geometry, SolveAimRecoversTarget) {
  AimParams p;
  const double yaw_now = 0.0;
  const double pitch_now = 13.0 * kDeg;
  const Vec3 target(0.30, 3.0, 1.05);
  const Vec3 p_pitch = world_to_pitch_pose(target, yaw_now, pitch_now);
  const AimSolution sol = solve_aim(p_pitch, yaw_now, pitch_now, p, 12.0);
  ASSERT_TRUE(sol.feasible);

  // 用解出的角度重建枪口与方向：水平分量必须严格指向目标
  const Mat3 rot = rot_z(sol.yaw) * rot_x(sol.pitch);
  const Vec3 muzzle = rot * Vec3(p.mount.muzzle_pos[0], p.mount.muzzle_pos[1], p.mount.muzzle_pos[2]);
  const Vec3 dir = rot * Vec3(0.0, 1.0, 0.0);
  const Vec3 to_target = target - muzzle;
  const double lhs = std::atan2(dir.x, dir.y);
  const double rhs = std::atan2(to_target.x, to_target.y);
  EXPECT_NEAR(lhs, rhs, 1e-6);
  EXPECT_GT(dir.z, 0.0);
}

TEST(Geometry, SolveAimInfeasibleWhenFar) {
  AimParams p;
  p.ballistic.max_range = 8.0;
  const AimSolution sol = solve_aim(Vec3(0.0, 20.0, 0.0), 0.0, 0.0, p, 12.0);
  EXPECT_FALSE(sol.feasible);
  EXPECT_FALSE(sol.reason.empty());
}
