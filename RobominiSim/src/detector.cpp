#include "robomini_vision_cpp/detector.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace robomini_vision {

const char* light_state_name(int state) {
  switch (state) {
    case kLightPending: return "pending";
    case kLightActive: return "active";
    default: return "off";
  }
}

double Blob::diag() const { return std::hypot(width, height); }
double Plate::area() const {
  double sum = 0.0;
  for (const auto& b : blobs) sum += b.area;
  return sum;
}

RuneDetector::RuneDetector(const AimParams& params) : params_(params) {
  const int k = std::max(1, params_.detect.morph_kernel);
  kernel_ = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(k, k));
}

cv::Mat RuneDetector::build_mask(const cv::Mat& bgr) const {
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  const DetectParams& d = params_.detect;

  cv::Mat mask;
  if (d.team == "red") {
    cv::Mat mask_a;
    cv::Mat mask_b;
    cv::inRange(hsv, cv::Scalar(d.hue_red_a[0], d.sat_min, d.val_min),
                cv::Scalar(d.hue_red_a[1], 255, 255), mask_a);
    cv::inRange(hsv, cv::Scalar(d.hue_red_b[0], d.sat_min, d.val_min),
                cv::Scalar(d.hue_red_b[1], 255, 255), mask_b);
    cv::bitwise_or(mask_a, mask_b, mask);
  } else {
    cv::inRange(hsv, cv::Scalar(d.hue_blue[0], d.sat_min, d.val_min),
                cv::Scalar(d.hue_blue[1], 255, 255), mask);
  }
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_);
  return mask;
}

std::vector<Blob> RuneDetector::find_blobs(const cv::Mat& mask) const {
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  const DetectParams& d = params_.detect;
  std::vector<Blob> blobs;
  blobs.reserve(contours.size());
  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < d.min_area || area > d.max_area) continue;
    const cv::RotatedRect rect = cv::minAreaRect(contour);
    const double w = rect.size.width;
    const double h = rect.size.height;
    if (std::min(w, h) < 2.0) continue;
    const double ratio = std::max(w, h) / std::max(1e-6, std::min(w, h));
    if (ratio > 6.0) continue;  // 灯条是 41x20 mm 短条，太扁不像
    Blob b;
    b.cx = rect.center.x;
    b.cy = rect.center.y;
    b.area = area;
    b.width = w;
    b.height = h;
    b.angle = rect.angle;
    blobs.push_back(b);
  }
  std::sort(blobs.begin(), blobs.end(),
            [](const Blob& a, const Blob& b) { return a.area > b.area; });
  return blobs;
}

namespace {
// 路径压缩的并查集查找（迭代实现，避免递归 lambda）
size_t uf_find(std::vector<size_t>& parent, size_t i) {
  while (parent[i] != i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}
}  // namespace

std::vector<std::vector<Blob>> RuneDetector::cluster(const std::vector<Blob>& blobs) const {
  const DetectParams& d = params_.detect;
  if (blobs.empty()) return {};

  // 阈值 = max(cluster_scale * 中位对角线, 下限)
  std::vector<double> diags;
  diags.reserve(blobs.size());
  for (const auto& b : blobs) diags.push_back(b.diag());
  std::sort(diags.begin(), diags.end());
  const double median = diags[diags.size() / 2];
  const double threshold = std::max(d.cluster_scale * median, d.cluster_floor_px);
  const double thr2 = threshold * threshold;

  const size_t n = blobs.size();
  std::vector<size_t> parent(n);
  for (size_t i = 0; i < n; ++i) parent[i] = i;

  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      const double dx = blobs[i].cx - blobs[j].cx;
      const double dy = blobs[i].cy - blobs[j].cy;
      if (dx * dx + dy * dy <= thr2) {
        const size_t ri = uf_find(parent, i);
        const size_t rj = uf_find(parent, j);
        if (ri != rj) parent[rj] = ri;
      }
    }
  }

  std::map<size_t, std::vector<Blob>> groups;
  for (size_t i = 0; i < n; ++i) groups[uf_find(parent, i)].push_back(blobs[i]);

  std::vector<std::vector<Blob>> out;
  out.reserve(groups.size());
  for (auto& kv : groups) out.push_back(std::move(kv.second));
  return out;
}

bool RuneDetector::make_plate(const std::vector<Blob>& group, Plate& out) const {
  const DetectParams& d = params_.detect;
  const int count = static_cast<int>(group.size());
  bool accept = false;
  for (int allowed : d.accept_counts) {
    if (count == allowed) accept = true;
  }
  if (!accept) return false;

  double total_area = 0.0;
  for (const auto& b : group) total_area += b.area;
  if (total_area < static_cast<double>(d.min_cluster_area)) return false;

  double cx = 0.0;
  double cy = 0.0;
  for (const auto& b : group) {
    cx += b.cx;
    cy += b.cy;
  }
  cx /= static_cast<double>(group.size());
  cy /= static_cast<double>(group.size());

  std::vector<double> radii;
  radii.reserve(group.size());
  for (const auto& b : group) radii.push_back(std::hypot(b.cx - cx, b.cy - cy));
  double mean_r = 0.0;
  for (double r : radii) mean_r += r;
  mean_r /= static_cast<double>(radii.size());
  double var = 0.0;
  for (double r : radii) var += (r - mean_r) * (r - mean_r);
  var /= static_cast<double>(radii.size());
  const double rtol = mean_r > 1e-6 ? std::sqrt(var) / mean_r : 1.0;
  // 4 根灯条应当近似共圆（正方形），否则多半是两块的灯条被误并
  if (count == 4 && rtol > d.square_rtol) return false;

  std::vector<std::pair<double, double>> ordered;
  ordered.reserve(group.size());
  for (const auto& b : group) ordered.emplace_back(b.cx, b.cy);
  std::sort(ordered.begin(), ordered.end(),
            [cx, cy](const std::pair<double, double>& p, const std::pair<double, double>& q) {
              return std::atan2(p.second - cy, p.first - cx) <
                     std::atan2(q.second - cy, q.first - cx);
            });

  out.blobs = group;
  out.state = (count >= 4) ? kLightPending : kLightActive;
  out.cx = cx;
  out.cy = cy;
  out.ordered = std::move(ordered);
  out.radial_rtol = rtol;
  out.score = total_area;
  return true;
}

DetectResult RuneDetector::detect(const cv::Mat& bgr) const {
  const int64 t0 = cv::getTickCount();
  DetectResult result;

  const cv::Mat mask = build_mask(bgr);
  const std::vector<Blob> blobs = find_blobs(mask);
  for (const auto& group : cluster(blobs)) {
    Plate plate;
    if (make_plate(group, plate)) result.plates.push_back(std::move(plate));
  }
  std::sort(result.plates.begin(), result.plates.end(),
            [](const Plate& a, const Plate& b) { return a.score > b.score; });

  for (size_t i = 0; i < result.plates.size(); ++i) {
    if (result.plates[i].state == kLightPending) {
      result.pending_index = static_cast<int>(i);
      break;
    }
  }
  result.mask_area = static_cast<double>(cv::countNonZero(mask));
  result.elapsed_ms =
      static_cast<double>(cv::getTickCount() - t0) / cv::getTickFrequency() * 1000.0;
  return result;
}

}  // namespace robomini_vision
