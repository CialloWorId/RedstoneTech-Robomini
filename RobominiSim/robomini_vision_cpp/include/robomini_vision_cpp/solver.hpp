// 四点 PnP 位姿解算（任务 3 的几何部分，OpenCV）。
//
// 为什么用灯条而不找靶板外轮廓：4 根灯条中心在靶板系里精确已知（距靶心 ±0.0475 m，
// 构成"转 45° 的正方形"），且带 emissive、图像对比度远高于暗色板面。
// 模型点（靶板系：x 切向、y 径向、z 垂直板面向外）：
//     (±a, 0, 0), (0, ±a, 0)      a = 0.0475
//
// **多策略**：不同 OpenCV 版本对共面四点求解的支持不一致（IPPE 4.1+、SQPNP 4.7+），
// 因此依次尝试 IPPE / SQPNP / EPNP / ITERATIVE，并各试一次反序点集，
// 取"精化后重投影误差最小且 z>0"的解。全部失败时通过 PnpDiag 说明原因。
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "robomini_vision_cpp/config.hpp"

namespace robomini_vision {

struct CameraIntrinsics {
  cv::Mat k;     // 3x3 CV_64F
  cv::Mat dist;  // 1xN CV_64F
  int width{1280};
  int height{720};
  static CameraIntrinsics from_params(const CameraParams& cam);
};

struct PoseResult {
  cv::Mat rvec;  // 3x1 CV_64F
  cv::Mat tvec;  // 3x1 CV_64F
  double reproj_err{0.0};
  double distance{0.0};
};

//: PnP 诊断信息（失败时用于定位，不影响正常路径）
struct PnpDiag {
  bool ok{false};
  double reproj_err{0.0};
  double tvec_z{0.0};
  int best_strategy{-1};
  bool best_reversed{false};
  int attempts{0};
  std::string reason;
  std::vector<std::string> trace;  // 每次尝试一行说明
};

// 4 根灯条在靶板系的坐标
cv::Mat object_points_square(double half_diag);

// 4 个灯条像素中心 -> 靶板位姿；失败返回 std::nullopt（diag 非空时写入原因）
std::optional<PoseResult> solve_plate_pose(const std::vector<std::pair<double, double>>& points_px,
                                           const AimParams& params,
                                           const CameraIntrinsics& intrinsics,
                                           PnpDiag* diag = nullptr);

}  // namespace robomini_vision
