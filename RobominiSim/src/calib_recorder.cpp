// 阈值标定录像工具（**仅供调试，不进最终判决路径**）。
//
// 把 /camera/image_raw 与 /rune/state 的真值对齐存盘，用于事后调 HSV 门限、
// 聚类阈值、灯态判据。比赛提交的算法不得读取 /rune/state —— 它在这里只是
// "参考答案"，用于人工核对。
//
// 参数：out_dir（默认 /tmp/rune_calib）、interval_s、max_frames、image_topic、state_topic
#include <cstdlib>
#include <fstream>
#include <algorithm>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <robomini_interfaces/msg/rune_state.hpp>

#include "robomini_vision_cpp/param_util.hpp"
#include "robomini_vision_cpp/ros_image.hpp"

namespace robomini_vision {

class CalibRecorder : public rclcpp::Node {
 public:
  CalibRecorder() : rclcpp::Node("robomini_calib_recorder") {
    out_dir_ = declare_parameter<std::string>("out_dir", "/tmp/rune_calib");
    interval_s_ = std::max(0.01, declare_number_param(*this, "interval_s", 0.2));
    max_frames_ = declare_parameter<int>("max_frames", 2000);

    system(("mkdir -p '" + out_dir_ + "'").c_str());
    index_.open(out_dir_ + "/index.csv", std::ios::out | std::ios::trunc);
    index_ << "index,stamp,image,json\n";

    const auto qos = rclcpp::SensorDataQoS();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        declare_parameter<std::string>("image_topic", "/camera/image_raw"), qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });
    state_sub_ = create_subscription<robomini_interfaces::msg::RuneState>(
        declare_parameter<std::string>("state_topic", "/rune/state"), 20,
        [this](robomini_interfaces::msg::RuneState::ConstSharedPtr msg) { on_state(msg); });

    RCLCPP_INFO(get_logger(), "标定录像 -> %s（间隔 %.2fs，最多 %d 帧）", out_dir_.c_str(),
                interval_s_, max_frames_);
  }

  ~CalibRecorder() override {
    if (index_.is_open()) index_.close();
  }

 private:
  double now_s() const { return this->get_clock()->now().seconds(); }

  void on_state(const robomini_interfaces::msg::RuneState::ConstSharedPtr& msg) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os << "{\n \"mode\": \"" << msg->mode << "\",\n"
       << " \"stage\": " << static_cast<int>(msg->stage) << ",\n"
       << " \"round\": " << msg->round << ",\n"
       << " \"hub_angle\": " << std::setprecision(6) << msg->hub_angle << ",\n"
       << " \"speed\": " << msg->speed << ",\n"
       << " \"target_states\": [";
    for (size_t i = 0; i < msg->target_states.size(); ++i) {
      os << static_cast<int>(msg->target_states[i]) << (i + 1 < msg->target_states.size() ? "," : "");
    }
    os << "],\n \"target_angles\": [";
    for (size_t i = 0; i < msg->target_angles.size(); ++i) {
      os << msg->target_angles[i] << (i + 1 < msg->target_angles.size() ? "," : "");
    }
    os << "],\n \"score\": " << msg->score << "\n}\n";
    state_json_ = os.str();
    has_state_ = true;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (count_ >= max_frames_ || !has_state_) return;
    const double now = now_s();
    if (now - last_save_ < interval_s_) return;
    last_save_ = now;

    cv::Mat frame;
    try {
      frame = image_msg_to_bgr(*msg);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "解码失败: %s", e.what());
      return;
    }
    if (frame.empty()) return;

    ++count_;
    std::ostringstream stem;
    stem << std::setw(6) << std::setfill('0') << count_;
    const std::string image_name = stem.str() + ".png";
    const std::string json_name = stem.str() + ".json";
    cv::imwrite(out_dir_ + "/" + image_name, frame);

    std::ofstream json(out_dir_ + "/" + json_name, std::ios::out | std::ios::trunc);
    json << state_json_;
    json.close();

    index_ << count_ << "," << now << "," << image_name << "," << json_name << "\n";
    index_.flush();
    if (count_ % 50 == 0) RCLCPP_INFO(get_logger(), "已录 %d 帧", count_);
  }

  std::string out_dir_;
  double interval_s_{0.2};
  int max_frames_{2000};
  int count_{0};
  double last_save_{0.0};
  std::string state_json_;
  bool has_state_{false};
  std::ofstream index_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr state_sub_;
};

}  // namespace robomini_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robomini_vision::CalibRecorder>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
