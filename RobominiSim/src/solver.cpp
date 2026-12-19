#include "robomini_vision_cpp/solver.hpp"

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/version.hpp>

namespace robomini_vision {
namespace {

const char* strategy_name(int flag) {
  switch (flag) {
    case cv::SOLVEPNP_IPPE: return "IPPE";
    case cv::SOLVEPNP_EPNP: return "EPNP";
    case cv::SOLVEPNP_ITERATIVE: return "ITERATIVE";
#if defined(CV_VERSION_MAJOR) && (CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7))
    case cv::SOLVEPNP_SQPNP: return "SQPNP";
#endif
    default: return "UNKNOWN";
  }
}

struct Attempt {
  bool ok{false};
  double reproj{1e9};
  cv::Mat rvec;
  cv::Mat tvec;
  int flag{0};
  int priority{99};  // 越小越优先（IPPE 族对共面四点最优）
};

double mean_reproj(const cv::Mat& model, const std::vector<cv::Point2d>& image,
                   const cv::Mat& rvec, const cv::Mat& tvec, const CameraIntrinsics& intr) {
  std::vector<cv::Point2d> projected;
  cv::projectPoints(model, rvec, tvec, intr.k, intr.dist, projected);
  if (projected.size() != image.size()) return 1e9;
  double sum = 0.0;
  for (size_t i = 0; i < image.size(); ++i) {
    const double dx = projected[i].x - image[i].x;
    const double dy = projected[i].y - image[i].y;
    sum += std::sqrt(dx * dx + dy * dy);
  }
  return sum / static_cast<double>(image.size());
}

Attempt try_once(int flag, int priority, const cv::Mat& model,
                 const std::vector<cv::Point2d>& image, const CameraIntrinsics& intr,
                 bool reversed, std::string& note) {
  Attempt attempt;
  attempt.flag = flag;
  attempt.priority = priority;
  std::vector<cv::Point2d> pts = image;
  if (reversed) pts.assign(image.rbegin(), image.rend());

  cv::Mat rvec;
  cv::Mat tvec;
  bool ok = false;
  try {
    ok = cv::solvePnP(model, pts, intr.k, intr.dist, rvec, tvec, false, flag);
  } catch (const cv::Exception& e) {
    note = std::string("solvePnP 抛异常: ") + e.what();
    return attempt;
  }
  if (!ok || rvec.empty() || tvec.empty()) {
    note = "solvePnP 返回失败";
    return attempt;
  }
  const double z = tvec.at<double>(2);
  if (!std::isfinite(z) || z <= 0.0) {
    note = "解在相机背后 (z<=0)";
    return attempt;
  }
  try {
    cv::solvePnPRefineLM(model, pts, intr.k, intr.dist, rvec, tvec);
  } catch (const cv::Exception&) {
    // 精化失败沿用原始解
  }
  try {
    attempt.reproj = mean_reproj(model, pts, rvec, tvec, intr);
  } catch (const cv::Exception& e) {
    note = std::string("projectPoints 抛异常: ") + e.what();
    return attempt;
  }
  if (!std::isfinite(attempt.reproj)) {
    note = "重投影非有限值";
    return attempt;
  }
  attempt.ok = true;
  attempt.rvec = rvec;
  attempt.tvec = tvec;
  return attempt;
}

}  // namespace

CameraIntrinsics CameraIntrinsics::from_params(const CameraParams& cam) {
  CameraIntrinsics out;
  out.k = cv::Mat::eye(3, 3, CV_64F);
  out.k.at<double>(0, 0) = cam.fx;
  out.k.at<double>(1, 1) = cam.fy;
  out.k.at<double>(0, 2) = cam.cx;
  out.k.at<double>(1, 2) = cam.cy;
  out.dist = cv::Mat(1, static_cast<int>(cam.dist.size()), CV_64F, cv::Scalar(0.0));
  for (size_t i = 0; i < cam.dist.size(); ++i) {
    out.dist.at<double>(0, static_cast<int>(i)) = cam.dist[i];
  }
  out.width = cam.width;
  out.height = cam.height;
  return out;
}

cv::Mat object_points_square(double half_diag) {
  const double a = half_diag;
  cv::Mat pts(4, 3, CV_64F);
  const double data[12] = {
      -a, 0.0, 0.0,
      0.0, -a, 0.0,
      a, 0.0, 0.0,
      0.0, a, 0.0,
  };
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 3; ++c) pts.at<double>(r, c) = data[r * 3 + c];
  }
  return pts;
}

std::optional<PoseResult> solve_plate_pose(const std::vector<std::pair<double, double>>& points_px,
                                           const AimParams& params,
                                           const CameraIntrinsics& intrinsics,
                                           PnpDiag* diag) {
  if (diag != nullptr) {
    diag->ok = false;
    diag->reproj_err = 1e9;
    diag->tvec_z = 0.0;
    diag->best_strategy = -1;
    diag->best_reversed = false;
    diag->attempts = 0;
    diag->reason.clear();
    diag->trace.clear();
  }
  if (points_px.size() != 4) {
    if (diag != nullptr) diag->reason = "灯条数不是 4";
    return std::nullopt;
  }
  if (intrinsics.k.rows != 3 || intrinsics.k.cols != 3) {
    if (diag != nullptr) diag->reason = "相机内参无效";
    return std::nullopt;
  }

  std::vector<cv::Point2d> image_points;
  image_points.reserve(4);
  for (const auto& p : points_px) image_points.emplace_back(p.first, p.second);
  const cv::Mat model_points = object_points_square(params.target.bar_half_diag);

  std::vector<int> flags{cv::SOLVEPNP_IPPE};
#if defined(CV_VERSION_MAJOR) && (CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7))
  flags.push_back(cv::SOLVEPNP_SQPNP);
#endif
  flags.push_back(cv::SOLVEPNP_EPNP);
  flags.push_back(cv::SOLVEPNP_ITERATIVE);

  // 共面四点的深度本质上是病态的（dz/dpx = z²/(f·a)），不同算法的深度会差 1~2 cm
  // 而重投影几乎一样。这里用"近似并列窗口 + 策略优先级"取解：
  // 重投影差距在 equivalent_px 以内时，优先 IPPE 族（专为共面四点设计）。
  constexpr double equivalent_px = 0.10;
  Attempt best;
  for (size_t fi = 0; fi < flags.size(); ++fi) {
    const int flag = flags[fi];
    const int priority = static_cast<int>(fi);
    for (int pass = 0; pass < 2; ++pass) {
      const bool reversed = (pass == 1);
      std::string note;
      Attempt attempt = try_once(flag, priority, model_points, image_points, intrinsics, reversed, note);
      if (diag != nullptr) {
        ++diag->attempts;
        std::string detail;
        if (attempt.ok) {
          char buf[48];
          std::snprintf(buf, sizeof(buf), "%.3f px", attempt.reproj);
          detail = buf;
        } else {
          detail = note.empty() ? "失败" : note;
        }
        diag->trace.push_back(std::string(strategy_name(flag)) + (reversed ? "(反序)" : "") +
                              ": " + detail);
      }
      if (!attempt.ok) continue;
      const bool clearly_better = attempt.reproj + equivalent_px < best.reproj;
      const bool tie = attempt.reproj <= best.reproj + equivalent_px;
      if (!best.ok || clearly_better || (tie && attempt.priority < best.priority) ||
          (tie && attempt.priority == best.priority && attempt.reproj < best.reproj)) {
        best = attempt;
      }
    }
  }

  if (!best.ok) {
    if (diag != nullptr) diag->reason = "所有策略都失败（IPPE/SQPNP/EPNP/ITERATIVE）";
    return std::nullopt;
  }
  if (diag != nullptr) {
    diag->reproj_err = best.reproj;
    diag->tvec_z = best.tvec.at<double>(2);
    diag->best_strategy = best.flag;
    diag->reason.clear();
  }
  if (best.reproj > params.solve.max_reproj_err) {
    if (diag != nullptr) {
      char buf[192];
      std::snprintf(buf, sizeof(buf), "重投影 %.2f px 超过上限 %.2f px", best.reproj,
                    params.solve.max_reproj_err);
      diag->reason = buf;
    }
    return std::nullopt;
  }

  PoseResult out;
  out.rvec = best.rvec;
  out.tvec = best.tvec;
  out.reproj_err = best.reproj;
  out.distance = std::sqrt(best.tvec.at<double>(0) * best.tvec.at<double>(0) +
                           best.tvec.at<double>(1) * best.tvec.at<double>(1) +
                           best.tvec.at<double>(2) * best.tvec.at<double>(2));
  if (diag != nullptr) diag->ok = true;
  return out;
}

}  // namespace robomini_vision
