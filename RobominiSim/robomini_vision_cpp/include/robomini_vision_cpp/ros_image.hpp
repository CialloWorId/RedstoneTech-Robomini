// ROS 图像消息 <-> cv::Mat（**不用 cv_bridge**：少一个依赖、少一类 ABI 问题）。
#pragma once

#include <cstring>
#include <stdexcept>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace robomini_vision {

// sensor_msgs/Image -> BGR Mat（支持 rgb8/bgr8/rgba8/bgra8/mono8）
inline cv::Mat image_msg_to_bgr(const sensor_msgs::msg::Image& msg) {
  const std::string encoding = msg.encoding;
  const int height = static_cast<int>(msg.height);
  const int width = static_cast<int>(msg.width);
  const size_t step = msg.step != 0 ? msg.step : static_cast<size_t>(width) * 3;

  if (encoding == "rgb8" || encoding == "bgr8") {
    cv::Mat view(height, width, CV_8UC3, const_cast<unsigned char*>(msg.data.data()),
                 step);
    cv::Mat bgr;
    if (encoding == "rgb8") {
      cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
    } else {
      bgr = view.clone();
    }
    return bgr;
  }
  if (encoding == "rgba8" || encoding == "bgra8") {
    cv::Mat view(height, width, CV_8UC4, const_cast<unsigned char*>(msg.data.data()), step);
    cv::Mat bgr;
    if (encoding == "rgba8") {
      cv::cvtColor(view, bgr, cv::COLOR_RGBA2BGR);
    } else {
      cv::cvtColor(view, bgr, cv::COLOR_BGRA2BGR);
    }
    return bgr;
  }
  if (encoding == "mono8" || encoding == "8UC1") {
    cv::Mat view(height, width, CV_8UC1, const_cast<unsigned char*>(msg.data.data()), step);
    cv::Mat bgr;
    cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
  }
  throw std::runtime_error("不支持的图像编码: " + encoding + "（请把相机桥接成 rgb8/bgr8）");
}

// BGR Mat -> sensor_msgs/Image（rgb8，逐行拷贝，安全）
inline void bgr_to_image_msg(const cv::Mat& bgr, const std::string& frame_id,
                             const builtin_interfaces::msg::Time& stamp,
                             sensor_msgs::msg::Image& out) {
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  out.header.frame_id = frame_id;
  out.header.stamp = stamp;
  out.height = static_cast<uint32_t>(rgb.rows);
  out.width = static_cast<uint32_t>(rgb.cols);
  out.encoding = "rgb8";
  out.is_bigendian = 0;
  out.step = static_cast<uint32_t>(rgb.cols * 3);
  out.data.resize(static_cast<size_t>(rgb.rows) * out.step);
  for (int r = 0; r < rgb.rows; ++r) {
    std::memcpy(out.data.data() + static_cast<size_t>(r) * out.step, rgb.ptr(r), out.step);
  }
}

// sensor_msgs/CameraInfo -> K / D
inline bool camera_info_to_intrinsics(const sensor_msgs::msg::CameraInfo& msg, cv::Mat& k,
                                      cv::Mat& dist) {
  if (msg.k[0] <= 0.0 || msg.k[4] <= 0.0) return false;
  k = cv::Mat::eye(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) k.at<double>(r, c) = msg.k[r * 3 + c];
  }
  dist = cv::Mat(1, static_cast<int>(msg.d.size()), CV_64F);
  for (size_t i = 0; i < msg.d.size(); ++i) dist.at<double>(0, static_cast<int>(i)) = msg.d[i];
  return true;
}

}  // namespace robomini_vision
