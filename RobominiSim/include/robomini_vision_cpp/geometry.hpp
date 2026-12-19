// 坐标系变换、弹道与云台转角解算（**纯标准库**，不依赖 ROS/OpenCV）。
//
// 坐标系约定（与 robomini_sim 完全一致，来自 assets/models/launcher/model.sdf）：
//
//   world / base_link : 原点在发射架底座，+X 右 / +Y 前 / +Z 上
//   pitch_link        : **+Y = 枪管方向**，+Z 上，+X = 俯仰转轴（右手，正转抬头）
//   cv camera         : OpenCV 相机系 x 右 / y 下 / z 前（光学轴）
//   gz camera sensor  : Gazebo 传感器系 x 前 / y 左 / z 上（光轴 = +X）
//
// 推导：SDF 里相机位姿 = t(0, 0.036, 0.075) + rpy(0,0,+90°)（相对 pitch_link），
// 即 p_link = Rz(90°)·p_sensor + t；Gazebo 光轴 +X 经 Rz(90°) 落到 +Y —— 与枪管同向。
// 把 sensor 系换成 OpenCV 系（p_sensor = M·p_cv，M = [[0,0,1],[-1,0,0],[0,-1,0]]）后：
//
//     p_pitch = [[1,0,0],[0,0,1],[0,-1,0]] · p_cv + t
//
// pitch_link 的世界姿态 = Rz(yaw)·Rx(pitch)（与 launcher_node 的 _quat_wxyz 同源），
// 底座固定在世界原点，故转角解算不需要额外外参。
#pragma once

#include <array>
#include <optional>
#include <string>

#include "robomini_vision_cpp/config.hpp"

namespace robomini_vision {

// ------------------------------------------------------------------ 基本类型
struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  Vec3() = default;
  Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

Vec3 operator+(const Vec3& a, const Vec3& b);
Vec3 operator-(const Vec3& a, const Vec3& b);
Vec3 operator*(const Vec3& a, double s);
double dot(const Vec3& a, const Vec3& b);
double norm(const Vec3& a);

struct Mat3 {
  double m[3][3]{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  Vec3 operator*(const Vec3& v) const;
  Mat3 operator*(const Mat3& other) const;
  Mat3 transposed() const;
};

Mat3 rot_x(double angle);
Mat3 rot_y(double angle);
Mat3 rot_z(double angle);
Mat3 rpy_to_matrix(double roll, double pitch, double yaw);
Mat3 quat_wxyz_to_matrix(const std::array<double, 4>& q);

double clamp(double v, double low, double high);

// ------------------------------------------------------ 相机 <-> pitch_link
Vec3 cv_to_pitch(const Vec3& p_cv, const MountParams& mount);
Vec3 pitch_to_cv(const Vec3& p_pitch, const MountParams& mount);

// ------------------------------------------------------ pitch_link <-> world
Vec3 pitch_pose_to_world(const Vec3& p_pitch, double yaw, double pitch);
Vec3 world_to_pitch_pose(const Vec3& p_world, double yaw, double pitch);

// ------------------------------------------------------------------ 弹道
// 打中水平距离 d、高差 h 的目标所需仰角（rad）。无解返回 std::nullopt。
// drag_k == 0 用真空解析解；否则数值积分（带缓存，可 60 Hz 调用）。
std::optional<double> ballistic_elevation(double d, double h, double v, const BallisticParams& cfg);

// -------------------------------------------------------------- 转角解算
struct AimSolution {
  double yaw{0.0};
  double pitch{0.0};
  double distance{0.0};
  bool feasible{false};
  std::string reason;
};

// 由 pitch_link 系下的目标位置解出云台**绝对关节角**（与 VisionToGimbal 同义）。
// 枪口相对俯仰轴有 0.095 m 偏移，用不动点迭代消掉。
AimSolution solve_aim(const Vec3& p_target_pitch, double yaw_now, double pitch_now,
                      const AimParams& params, double bullet_speed);

// 两个 (yaw,pitch) 的欧氏角差，用于开火容差判断
double angle_error(double yaw_a, double pitch_a, double yaw_b, double pitch_b);

}  // namespace robomini_vision
