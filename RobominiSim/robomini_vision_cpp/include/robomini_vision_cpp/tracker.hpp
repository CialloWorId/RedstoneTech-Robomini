// 目标锁定、角速度估计与提前量。
//
// 能量机关 SMALL/BIG 阶段以 ω ∈ [1.884, 2.0] rad/s 旋转（绕 world +Y），靶板在
// X-Z 平面内做圆周运动；90 ms 延迟 ≈ 10°，不做提前量必然打飞。
// 做法：对解算出的**期望云台角**做时间序列最小二乘线性拟合 -> 角速度 ->
// 按 latency_s 外推，同时把角速度作为 VisionToGimbal 的速度前馈下发。
#pragma once

#include <deque>
#include <optional>
#include <tuple>

#include "robomini_vision_cpp/config.hpp"

namespace robomini_vision {

struct AimState {
  double yaw{0.0};
  double pitch{0.0};
  double stamp{0.0};
  double distance{0.0};
  bool feasible{false};
};

struct Prediction {
  double yaw{0.0};
  double pitch{0.0};
  double yaw_rate{0.0};
  double pitch_rate{0.0};
  bool locked{false};
  int samples{0};
};

class AimTracker {
 public:
  explicit AimTracker(const SolveParams& cfg) : cfg_(cfg) {}

  void update(const AimState& state);
  void miss();
  void reset();

  std::optional<Prediction> predict(double now) const;

  bool locked() const { return locked_; }
  const AimState* last() const { return has_last_ ? &last_ : nullptr; }

 private:
  std::pair<double, double> rates() const;

  SolveParams cfg_;
  std::deque<std::tuple<double, double, double>> history_;
  int locked_count_{0};
  int lost_count_{0};
  bool locked_{false};
  AimState last_;
  bool has_last_{false};
};

}  // namespace robomini_vision
