// 参数读取小工具：容忍"整数写法覆盖 double 参数"。
//
// 背景：rclcpp 不允许用整数覆写 double 参数（会抛 InvalidParameterTypeException）：
//     ros2 run ... --ros-args -p record_fps:=30        ← 崩
//     ros2 run ... --ros-args -p record_fps:=30.0      ← 正常
// 这个工具先读命令行覆写的**实际类型**，再按该类型声明参数，从而两种写法都能用。
#pragma once

#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace robomini_vision {

//: 声明一个"数值型"参数，整数/浮点写法都接受，一律返回 double
inline double declare_number_param(rclcpp::Node& node, const std::string& name,
                                   double default_value) {
  const auto overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const auto it = overrides.find(name);
  if (it != overrides.end() &&
      it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    // 用户写的是整数 → 用 int64 声明，再转成 double
    const int64_t declared =
        node.declare_parameter<int64_t>(name, static_cast<int64_t>(default_value));
    return static_cast<double>(declared);
  }
  return node.declare_parameter<double>(name, default_value);
}

//: 同上，但承认 0/1 这类整数布尔写法
inline bool declare_bool_param(rclcpp::Node& node, const std::string& name, bool default_value) {
  const auto overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  const auto it = overrides.find(name);
  if (it != overrides.end() &&
      it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return node.declare_parameter<int64_t>(name, default_value ? 1 : 0) != 0;
  }
  return node.declare_parameter<bool>(name, default_value);
}

}  // namespace robomini_vision
