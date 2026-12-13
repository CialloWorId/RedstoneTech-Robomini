// 能量机关靶板与灯条检测（任务 1）。
//
// 仿真侧光效契约（gz_plugins/src/RobominiSim.cc::ApplyLights）：
//   每靶 4 根灯条：bar_radial_inner / bar_radial_outer（径向）+
//                  bar_tangential_1 / bar_tangential_2（切向）
//   待激活 pending  -> 径向 + 切向全亮（4 根）
//   已激活 active   -> 只有切向亮（2 根）
//   未激活 off       -> 全灭（RGB 0.02）
//   亮着的灯条带满 emissive，颜色 = 己方队伍色（蓝 (0,0.25,1) / 红 (1,0.08,0.05)）
//
// 所以灯态主判据 = **同一靶板上亮灯条的数量**：4 = pending，2 = active。
#pragma once

#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "robomini_vision_cpp/config.hpp"

namespace robomini_vision {

enum LightState { kLightOff = 0, kLightPending = 1, kLightActive = 2 };

const char* light_state_name(int state);

struct Blob {
  double cx{0.0};
  double cy{0.0};
  double area{0.0};
  double width{0.0};
  double height{0.0};
  double angle{0.0};
  double diag() const;
};

struct Plate {
  std::vector<Blob> blobs;
  int state{kLightOff};
  double cx{0.0};
  double cy{0.0};
  // 按绕质心极角排序后的灯条中心，PnP 用
  std::vector<std::pair<double, double>> ordered;
  double radial_rtol{0.0};
  double score{0.0};
  double area() const;
  std::string state_name() const { return light_state_name(state); }
};

struct DetectResult {
  std::vector<Plate> plates;
  int pending_index{-1};   // -1 表示没有待激活靶
  double mask_area{0.0};
  double elapsed_ms{0.0};
  bool found() const { return pending_index >= 0; }
  const Plate* pending() const {
    return pending_index >= 0 ? &plates[static_cast<size_t>(pending_index)] : nullptr;
  }
};

class RuneDetector {
 public:
  explicit RuneDetector(const AimParams& params);

  cv::Mat build_mask(const cv::Mat& bgr) const;
  std::vector<Blob> find_blobs(const cv::Mat& mask) const;
  std::vector<std::vector<Blob>> cluster(const std::vector<Blob>& blobs) const;
  // 把一簇灯条变成 Plate；根数不在 accept_counts 或几何不合法时返回 false
  bool make_plate(const std::vector<Blob>& group, Plate& out) const;
  DetectResult detect(const cv::Mat& bgr) const;

  const AimParams& params() const { return params_; }

 private:
  AimParams params_;
  cv::Mat kernel_;
};

}  // namespace robomini_vision
