// 实时显示节点（任务 2：调用相机并实时显示 + 标注）。
//
// 优先显示 /vision/debug_image（标注图）；若自瞄节点没起，就直接显示
// /camera/image_raw 的原始画面 —— 保证"能看到相机画面"这件事独立成立。
//
// 参数：
//   annotated_topic / raw_topic  话题名
//   record_path                  录像输出 mp4 路径（空=不录）—— 展示视频直接用
//   record_fps                   录像帧率
//   save_snapshot_dir            按 s 键抓图目录（空=不抓）—— 技术文档配图
//   headless                     无窗口模式（远程/服务器）
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "robomini_vision_cpp/param_util.hpp"
#include "robomini_vision_cpp/ros_image.hpp"

namespace robomini_vision {

class DebugViewNode : public rclcpp::Node {
 public:
  DebugViewNode() : rclcpp::Node("robomini_debug_view") {
    annotated_topic_ = declare_parameter<std::string>("annotated_topic", "/vision/debug_image");
    raw_topic_ = declare_parameter<std::string>("raw_topic", "/camera/image_raw");
    window_name_ = declare_parameter<std::string>("window_name", "robomini vision");
    record_path_ = declare_parameter<std::string>("record_path", "");
    record_fps_ = declare_number_param(*this, "record_fps", 30.0);
    snapshot_dir_ = declare_parameter<std::string>("save_snapshot_dir", "");
    // >0 时每隔这么多秒自动存一张 png（用于无人值守地采集任务1/2 证据）
    snapshot_interval_s_ = declare_number_param(*this, "snapshot_interval_s", 0.0);
    bool headless = declare_bool_param(*this, "headless", false);
    const char* display = std::getenv("DISPLAY");
    const char* wayland = std::getenv("WAYLAND_DISPLAY");
    headless_ = headless || (display == nullptr && wayland == nullptr);

    start_ = wall_s();

    const auto qos = rclcpp::SensorDataQoS();
    annotated_sub_ = create_subscription<sensor_msgs::msg::Image>(
        annotated_topic_, qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { handle(msg, true); });
    raw_sub_ = create_subscription<sensor_msgs::msg::Image>(
        raw_topic_, qos, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { handle(msg, false); });

    if (!record_path_.empty()) {
      RCLCPP_INFO(get_logger(), "将录像到 %s", record_path_.c_str());
    }
    if (headless_) {
      RCLCPP_INFO(get_logger(), "无 DISPLAY，进入 headless 模式（只录像/不弹窗）");
    }
  }

  ~DebugViewNode() override {
    if (writer_.isOpened()) writer_.release();
    if (!headless_) cv::destroyAllWindows();
    const double elapsed = std::max(1e-6, wall_s() - start_);
    RCLCPP_INFO(get_logger(), "共显示 %d 帧，平均 %.1f fps，保存截图 %d 张", frames_,
                frames_ / elapsed, snapshots_);
  }

 private:
  double now_s() const { return this->get_clock()->now().seconds(); }

  // 帧率统计用墙钟（仿真时间随 RTF 变化，会算出 0.0 fps 这类假象）
  static double wall_s() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
  }

  void handle(const sensor_msgs::msg::Image::ConstSharedPtr& msg, bool annotated) {
    // 标注图来了就不再显示原图，避免两边抢窗口
    if (!annotated && last_source_annotated_ && wall_s() - last_annotated_time_ < 1.0) return;

    cv::Mat frame;
    try {
      frame = image_msg_to_bgr(*msg);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "解码失败: %s", e.what());
      return;
    }
    if (frame.empty()) return;
    last_source_annotated_ = annotated;
    if (annotated) last_annotated_time_ = wall_s();
    ++frames_;

    if (!record_path_.empty()) {
      if (!writer_.isOpened()) {
        writer_.open(record_path_, cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
                     std::max(1.0, record_fps_), frame.size());
        if (!writer_.isOpened()) {
          RCLCPP_ERROR(get_logger(), "无法打开录像文件 %s", record_path_.c_str());
          record_path_.clear();
        }
      }
      if (writer_.isOpened()) writer_.write(frame);
    }

    // 定时自动抓帧（headless 也生效，便于自动化采集证据）
    if (snapshot_interval_s_ > 0.0 && !snapshot_dir_.empty()) {
      const double now = wall_s();
      if (now - last_snapshot_ >= snapshot_interval_s_) {
        last_snapshot_ = now;
        save_snapshot(frame);
      }
    }

    if (headless_) return;

    cv::imshow(window_name_, frame);
    const int key = cv::waitKey(1) & 0xFF;
    if (key == 'q') {
      rclcpp::shutdown();
    } else if (key == 's' && !snapshot_dir_.empty()) {
      save_snapshot(frame);
    }
  }

  void save_snapshot(const cv::Mat& frame) {
    const std::string path = snapshot_dir_ + "/snap_" +
                             std::to_string(static_cast<long long>(wall_s() * 1000.0)) + ".png";
    if (cv::imwrite(path, frame)) {
      ++snapshots_;
      RCLCPP_INFO(get_logger(), "已保存 %s", path.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "保存失败 %s", path.c_str());
    }
  }

  std::string annotated_topic_;
  std::string raw_topic_;
  std::string window_name_;
  std::string record_path_;
  std::string snapshot_dir_;
  double snapshot_interval_s_{0.0};
  double last_snapshot_{0.0};
  int snapshots_{0};
  double record_fps_{30.0};
  bool headless_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr annotated_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
  cv::VideoWriter writer_;
  bool last_source_annotated_{false};
  double last_annotated_time_{0.0};
  double start_{0.0};
  int frames_{0};
};

}  // namespace robomini_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robomini_vision::DebugViewNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
