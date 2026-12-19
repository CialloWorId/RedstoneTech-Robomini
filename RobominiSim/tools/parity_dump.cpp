// 跨语言等值校验：用**纯标准库**打印一组固定用例的数值结果。
//
// 与 tools/PARITY_EXPECTED.txt 逐行对比即可确认 C++ 移植与已验证的 Python 实现一致：
//
//   ros2 run robomini_vision_cpp parity_dump > /tmp/parity_actual.txt
//   python3 tools/compare_parity.py tools/PARITY_EXPECTED.txt /tmp/parity_actual.txt
//
// 无差异即代表：坐标系变换、弹道（真空/带阻力）、云台转角解算 三块数学与 Python 完全一致。
#include <cmath>
#include <cstdio>
#include <string>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/geometry.hpp"

using namespace robomini_vision;

namespace {

// 输出格式固定为 "<用例名>\t<数值...>"，与 tools/PARITY_EXPECTED.txt 完全对应
void emit3(const char* name, const Vec3& v) {
  std::printf("%s\t%.9f %.9f %.9f\n", name, v.x, v.y, v.z);
}

void emit1(const char* name, double value) {
  std::printf("%s\t%.9f\n", name, value);
}

void emit_solution(const char* name, const AimSolution& s) {
  std::printf("%s\t%.9f %.9f %.9f\n", name, s.yaw, s.pitch, s.distance);
}

}  // namespace

int main() {
  AimParams params;  // 内置默认值与 config/aim_params.yaml 相同

  emit3("cv_to_pitch(0.05,-0.02,3.0)", cv_to_pitch(Vec3(0.05, -0.02, 3.0), params.mount));
  emit3("pitch2world(0.3,3.0,0.2|yaw0.1,p0.25)",
        pitch_pose_to_world(Vec3(0.3, 3.0, 0.2), 0.1, 0.25));
  emit3("world2pitch(0.3,3.0,1.05|yaw0,p0.2286)",
        world_to_pitch_pose(Vec3(0.3, 3.0, 1.05), 0.0, 0.2286));

  const auto e1 = ballistic_elevation(3.0, 0.7, 12.0, params.ballistic);
  emit1("ballistic(3.0,0.7,v12)", e1.value_or(NAN));
  const auto e2 = ballistic_elevation(5.0, -0.2, 12.0, params.ballistic);
  emit1("ballistic(5.0,-0.2,v12)", e2.value_or(NAN));

  emit_solution("solve_aim1_yaw_pitch_dist",
                solve_aim(Vec3(0.30, 2.885, 0.75), 0.0, 13.0 * M_PI / 180.0, params, 12.0));
  emit_solution("solve_aim2_yaw_pitch_dist",
                solve_aim(Vec3(-0.55, 3.4, 0.15), 0.30, 0.10, params, 12.0));

  BallisticParams b15 = params.ballistic;
  b15.drag_k = 0.15;
  const auto d1 = ballistic_elevation(4.0, 0.5, 12.0, b15);
  emit1("drag_k15_d4.0_h0.5_v12", d1.value_or(NAN));

  BallisticParams b30 = params.ballistic;
  b30.drag_k = 0.30;
  const auto d2 = ballistic_elevation(4.0, 0.2, 12.0, b30);
  emit1("drag_k30_d4.0_h0.2_v12", d2.value_or(NAN));

  const auto d3 = ballistic_elevation(4.0, 0.5, 12.0, b30);
  emit1("drag_k30_d4.0_h0.5_v12_infeasible", d3.has_value() ? 0.0 : 1.0);
  return 0;
}
