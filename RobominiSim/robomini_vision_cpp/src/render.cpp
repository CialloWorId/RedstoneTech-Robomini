#include "robomini_vision_cpp/render.hpp"

#include <cmath>
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace robomini_vision {
namespace {

const cv::Scalar kColorPending(0, 0, 255);   // 红：待激活（唯一有效目标）
const cv::Scalar kColorActive(0, 200, 0);    // 绿：已激活
const cv::Scalar kColorBlob(255, 200, 0);    // 青：灯条
const cv::Scalar kColorText(255, 255, 255);
const cv::Scalar kColorAxis(0, 255, 255);

cv::Scalar plate_color(int state) {
  if (state == kLightPending) return kColorPending;
  if (state == kLightActive) return kColorActive;
  return cv::Scalar(128, 128, 128);
}

void draw_plate(cv::Mat& frame, const Plate& plate) {
  const cv::Scalar color = plate_color(plate.state);
  std::vector<cv::Point2f> pts;
  pts.reserve(plate.blobs.size());
  for (const auto& b : plate.blobs) {
    pts.emplace_back(static_cast<float>(b.cx), static_cast<float>(b.cy));
  }
  if (pts.size() >= 2) {
    const cv::RotatedRect rect = cv::minAreaRect(pts);
    cv::Point2f corners[4];
    rect.points(corners);
    std::vector<cv::Point> poly;
    poly.reserve(4);
    for (const auto& c : corners) poly.emplace_back(cvRound(c.x), cvRound(c.y));
    cv::polylines(frame, poly, true, color, 2);
  }
  for (const auto& b : plate.blobs) {
    const int w = std::max(2, static_cast<int>(std::lround(b.width)));
    const int h = std::max(2, static_cast<int>(std::lround(b.height)));
    const int x0 = static_cast<int>(std::lround(b.cx - w / 2.0));
    const int y0 = static_cast<int>(std::lround(b.cy - h / 2.0));
    cv::rectangle(frame, cv::Rect(x0, y0, w, h), kColorBlob, 1);
  }
  const int cx = static_cast<int>(std::lround(plate.cx));
  const int cy = static_cast<int>(std::lround(plate.cy));
  cv::circle(frame, cv::Point(cx, cy), 3, color, cv::FILLED);
  const std::string label =
      std::string(plate.state_name()) + " n=" + std::to_string(plate.blobs.size());
  cv::putText(frame, label, cv::Point(cx + 6, cy - 6), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
              cv::LINE_AA);
}

std::string fmt_double(const char* label, double value, const char* unit = "") {
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os << label << std::setprecision(2) << value << unit;
  return os.str();
}

}  // namespace

cv::Mat draw_frame_report(const cv::Mat& frame_bgr, const FrameReport& report,
                          const AimParams& params, double fps, bool inplace) {
  (void)params;
  cv::Mat out = inplace ? frame_bgr : frame_bgr.clone();

  for (const auto& plate : report.detect.plates) draw_plate(out, plate);

  if (report.detect.pending() != nullptr) {
    const Plate* pending = report.detect.pending();
    cv::drawMarker(out,
                   cv::Point(static_cast<int>(std::lround(pending->cx)),
                             static_cast<int>(std::lround(pending->cy))),
                   kColorPending, cv::MARKER_CROSS, 26, 2);
  }

  std::vector<std::string> lines;
  {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os << "FPS " << std::setprecision(1) << fps << "  detect " << report.detect.elapsed_ms
       << "ms";
    lines.push_back(os.str());
  }
  {
    std::ostringstream os;
    os << "plates " << report.detect.plates.size()
       << "  pending=" << (report.detect.found() ? "yes" : "no");
    lines.push_back(os.str());
  }
  if (report.pose.has_value()) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os << "PnP dist " << std::setprecision(2) << report.pose->distance << "m  reproj "
       << report.pose->reproj_err << "px";
    lines.push_back(os.str());
  }
  if (report.solution.has_value()) {
    lines.push_back(fmt_double("aim yaw ", report.solution->yaw * 180.0 / M_PI, "deg") +
                    fmt_double("  pitch ", report.solution->pitch * 180.0 / M_PI, "deg"));
  }
  if (report.prediction.has_value()) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os << std::setprecision(2) << "rate yaw " << report.prediction->yaw_rate << " pitch "
       << report.prediction->pitch_rate << " rad/s  samples " << report.prediction->samples;
    lines.push_back(os.str());
  }
  {
    std::ostringstream os;
    os << "cmd mode=" << report.command.mode
       << " locked=" << (report.command.locked ? "True" : "False") << " " << report.command.reason;
    lines.push_back(os.str());
  }

  for (size_t i = 0; i < lines.size(); ++i) {
    cv::putText(out, lines[i], cv::Point(10, 22 + 20 * static_cast<int>(i)),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, kColorText, 1, cv::LINE_AA);
  }

  // 画面中心十字：相机光轴 = 枪管方向
  const int cx = out.cols / 2;
  const int cy = out.rows / 2;
  cv::line(out, cv::Point(cx - 14, cy), cv::Point(cx + 14, cy), kColorAxis, 1);
  cv::line(out, cv::Point(cx, cy - 14), cv::Point(cx, cy + 14), kColorAxis, 1);
  return out;
}

}  // namespace robomini_vision
