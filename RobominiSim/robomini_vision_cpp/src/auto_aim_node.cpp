// 自瞄主节点：相机 -> 识别 -> 位姿 -> 云台指令。
//
// 订阅: /camera/image_raw (sensor_msgs/Image)
//       /camera/camera_info (sensor_msgs/CameraInfo)
//       /gimbal_to_vision (robomini_interfaces/GimbalToVision)
// 发布: /vision_to_gimbal (robomini_interfaces/VisionToGimbal)
//       /vision/debug_image (sensor_msgs/Image，可选)
//
// 参数: config_file（参数 YAML）、control_mode（-1 用 YAML 默认）、publish_debug、command_rate
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/pipeline.hpp"
#include "robomini_vision_cpp/render.hpp"
#include "robomini_vision_cpp/param_util.hpp"
#include "robomini_vision_cpp/ros_image.hpp"

namespace robomini_vision {

class AutoAimNode : public rclcpp::Node {
 public:
  AutoAimNode() : rclcpp::Node("robomini_auto_aim") {
    config_file_ = declare_parameter<std::string>("config_file", std::string());
    const int control_mode = declare_parameter<int>("control_mode", -1);
    publish_debug_ = declare_bool_param(*this, "publish_debug", true);
    const double command_rate = declare_number_param(*this, "command_rate", 20.0);
    command_timeout_ = declare_number_param(*this, "command_timeout", 0.8);

    params_ = AimParams();
    if (!config_file_.empty()) params_.load(config_file_);
    mode_ = (control_mode < 0) ? params_.control_mode_default : control_mode;
    params_.dump();

    pipeline_ = std::make_unique<AimPipeline>(params_);
    gimbal_.bullet_speed = params_.ballistic.bullet_speed;

    const auto sensor_qos = rclcpp::SensorDataQoS();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        declare_parameter<std::string>("image_topic", "/camera/image_raw"), sensor_qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        declare_parameter<std::string>("camera_info_topic", "/camera/camera_info"), sensor_qos,
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { on_camera_info(msg); });
    gimbal_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
        declare_parameter<std::string>("gimbal_topic", "/gimbal_to_vision"), 50,
        [this](robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg) { on_gimbal(msg); });

    command_pub_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>(
        declare_parameter<std::string>("command_topic", "/vision_to_gimbal"), 10);
    if (publish_debug_) {
      debug_pub_ = create_publisher<sensor_msgs::msg::Image>(
          declare_parameter<std::string>("debug_topic", "/vision/debug_image"), 2);
    }
    const double rate = std::max(1.0, command_rate);
    watchdog_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                        [this]() { on_timer(); });

    RCLCPP_INFO(get_logger(), "robomini_vision_cpp 启动：team=%s mode=%d bullet=%.1f m/s drag_k=%.2f",
                params_.detect.team.c_str(), mode_, params_.ballistic.bullet_speed,
                params_.ballistic.drag_k);
  }

 private:
  double now_s() const { return this->get_clock()->now().seconds(); }

  // 看门狗必须用**墙钟**：use_sim_time 下仿真时间会随 RTF 变化，
  // RTF>1 时 100 ms 墙钟可能对应 300+ ms 仿真时间，用仿真时间判"相机断流"会误报。
  static double wall_s() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
  }

  void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg) {
    cv::Mat k;
    cv::Mat d;
    if (!camera_info_to_intrinsics(*msg, k, d)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info 的 fx/fy 无效，已忽略");
      return;
    }
    pipeline_->update_intrinsics(k, d, static_cast<int>(msg->width),
                                static_cast<int>(msg->height));
  }

  void on_gimbal(const robomini_interfaces::msg::GimbalToVision::ConstSharedPtr& msg) {
    gimbal_.yaw = msg->yaw;
    gimbal_.pitch = msg->pitch;
    gimbal_.yaw_rate = msg->yaw_vel;
    gimbal_.pitch_rate = msg->pitch_vel;
    gimbal_.bullet_speed = msg->bullet_speed > 1e-3 ? msg->bullet_speed : params_.ballistic.bullet_speed;
    double qnorm = 0.0;
    for (size_t i = 0; i < 4; ++i) {
      gimbal_.quat[i] = msg->q[i];
      qnorm += std::abs(msg->q[i]);
    }
    gimbal_.has_quat = qnorm > 1e-6;
    gimbal_.stamp = now_s();
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    cv::Mat frame;
    try {
      frame = image_msg_to_bgr(*msg);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "图像解码失败: %s", e.what());
      return;
    }
    if (frame.empty()) return;
    last_image_time_ = wall_s();

    const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    const FrameReport report = pipeline_->process(frame, stamp, gimbal_, mode_);
    publish_command(report.command);

    ++frame_count_;
    const double now = now_s();
    if (now - fps_t0_ > 0.5) {
      fps_ = frame_count_ / (now - fps_t0_);
      fps_t0_ = now;
      frame_count_ = 0;
    }
    if (now - last_fps_report_ > 5.0) {
      last_fps_report_ = now;
      RCLCPP_INFO(get_logger(), "相机帧率 %.1f Hz（低于 15 Hz 时建议降低 SDF 相机分辨率）",
                  fps_ > 0.0 ? fps_ : frame_count_ / std::max(0.2, now - fps_t0_));
    }
    if (debug_pub_) {
      const cv::Mat annotated = draw_frame_report(frame, report, params_, fps_);
      sensor_msgs::msg::Image out;
      bgr_to_image_msg(annotated, msg->header.frame_id.empty() ? "camera" : msg->header.frame_id,
                       msg->header.stamp, out);
      debug_pub_->publish(out);
    }
  }

  void publish_command(const AimCommand& command) {
    // mode 掉到 0 时报一次原因（节流），避免"为什么不开火"只能靠猜
    if (command.mode == 0 && last_mode_ != 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "指令切到 mode=0：%s",
                           command.reason.c_str());
    }
    last_mode_ = command.mode;
    robomini_interfaces::msg::VisionToGimbal out;
    const bool finite = std::isfinite(command.yaw) && std::isfinite(command.pitch) &&
                        std::isfinite(command.yaw_vel) && std::isfinite(command.pitch_vel);
    if (!finite) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "解算出现非有限值，本帧改为 mode=0");
      out.mode = 0;
    } else {
      out.mode = static_cast<uint8_t>(command.mode);
      out.yaw = command.yaw;
      out.pitch = command.pitch;
      out.yaw_vel = command.yaw_vel;
      out.pitch_vel = command.pitch_vel;
      out.yaw_acc = command.yaw_acc;
      out.pitch_acc = command.pitch_acc;
    }
    command_pub_->publish(out);
    last_cmd_ = out;
    has_last_cmd_ = true;
  }

  // 看门狗：低帧率相机（如 5 fps）下帧间隔本就有 200~400 ms 抖动，
  // 一超时就归零会把指令打回 mode=0、把搜索/闭环全部打断。
  // 因此这里先**保持上一条指令**（喂伺服），只有真正断流超过 command_timeout 才归零。
  void on_timer() {
    const double now = wall_s();
    if (last_image_time_ <= 0.0) return;

    const double gap = now - last_image_time_;
    if (gap <= command_timeout_) {
      if (has_last_cmd_) command_pub_->publish(last_cmd_);  // keep-alive
      return;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "相机断流 %.2f s（>%.2f s），下发 mode=0",
                         gap, command_timeout_);
    robomini_interfaces::msg::VisionToGimbal out;
    out.mode = 0;
    command_pub_->publish(out);
    has_last_cmd_ = false;
    last_image_time_ = now;
  }

  std::string config_file_;
  AimParams params_;
  int mode_{1};
  bool publish_debug_{true};
  std::unique_ptr<AimPipeline> pipeline_;
  GimbalState gimbal_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  int last_mode_{0};
  double command_timeout_{0.8};
  robomini_interfaces::msg::VisionToGimbal last_cmd_;
  bool has_last_cmd_{false};
  double last_image_time_{0.0};
  double fps_{0.0};
  double last_fps_report_{0.0};
  double fps_t0_{0.0};
  int frame_count_{0};
};

}  // namespace robomini_vision

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robomini_vision::AutoAimNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
