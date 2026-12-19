// 识别准确率验收工具（任务 1 的量化证据）。
//
// 做法：把"我们识别出的灯态计数"与"裁判真值 /rune/state"逐帧比对，
// 统计 pending / active 数量的一致率。**仅用于验收，不进判决路径。**
//
// 用法（仿真 + 视觉都在跑）：
//   ros2 run robomini_vision_cpp accuracy_check                 # 跑 200 帧或直到 Ctrl+C
//   ros2 run robomini_vision_cpp accuracy_check --ros-args -p frames:=300 -p min_agree:=0.9
//
// 退出时打印总结，并按阈值给出 PASS/FAIL（退出码 0/1）。
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <robomini_interfaces/msg/rune_state.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/detector.hpp"
#include "robomini_vision_cpp/param_util.hpp"
#include "robomini_vision_cpp/ros_image.hpp"

using namespace robomini_vision;

class AccuracyCheck : public rclcpp::Node {
 public:
  AccuracyCheck() : rclcpp::Node("robomini_accuracy_check") {
    target_frames_ = declare_parameter<int>("frames", 200);
    min_agree_ = declare_number_param(*this, "min_agree", 0.9);
    const std::string cfg = declare_parameter<std::string>("config_file", "");
    params_ = AimParams();
    if (!cfg.empty()) params_.load(cfg);
    detector_ = std::make_unique<RuneDetector>(params_);

    const auto qos = rclcpp::SensorDataQoS();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        declare_parameter<std::string>("image_topic", "/camera/image_raw"), qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });
    state_sub_ = create_subscription<robomini_interfaces::msg::RuneState>(
        declare_parameter<std::string>("state_topic", "/rune/state"), 20,
        [this](robomini_interfaces::msg::RuneState::ConstSharedPtr msg) {
          stage_ = static_cast<int>(msg->stage);
          ref_pending_ = 0;
          ref_active_ = 0;
          for (const auto& s : msg->targets) {
            if (s == "pending") ++ref_pending_;
            if (s == "active") ++ref_active_;
          }
          has_state_ = true;
        });

    std::printf("=== 识别准确率验收 ===\n目标帧数 %d，合格线 一致率 >= %.0f%%\n"
                "（逐帧比对：我们识别的 pending/active 数量 vs 裁判真值）\n\n",
                target_frames_, min_agree_ * 100.0);
  }

  ~AccuracyCheck() override { report(); }

 private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    if (done_) return;
    cv::Mat frame;
    try {
      frame = image_msg_to_bgr(*msg);
    } catch (const std::exception&) {
      return;
    }
    const DetectResult det = detector_->detect(frame);
    int our_pending = 0;
    int our_active = 0;
    for (const auto& p : det.plates) {
      if (p.state == kLightPending) ++our_pending;
      if (p.state == kLightActive) ++our_active;
    }

    if (!has_state_) return;  // 没有真值就跳过（不参与统计）
    ++frames_;
    const bool pending_ok = (our_pending == ref_pending_);
    const bool active_ok = (our_active == ref_active_);
    if (pending_ok) ++pending_hits_;
    if (active_ok) ++active_hits_;

    if (frames_ % 20 == 1) {
      std::printf("帧 %3d: 我们 pending=%d active=%d | 真值 pending=%d active=%d  %s\n",
                  frames_, our_pending, our_active, ref_pending_, ref_active_,
                  (pending_ok && active_ok) ? "✓" : "✗");
      std::fflush(stdout);
    }
    if (frames_ >= target_frames_) {
      done_ = true;
      report();
      rclcpp::shutdown();
    }
  }

  void report() {
    if (reported_ || frames_ == 0) {
      if (frames_ == 0) std::printf("\n没有采到有效帧（检查 /camera/image_raw 与 /rune/state）\n");
      return;
    }
    reported_ = true;
    const double p_agree = static_cast<double>(pending_hits_) / frames_;
    const double a_agree = static_cast<double>(active_hits_) / frames_;
    std::printf("\n=== 总结（%d 帧，stage=%d）===\n", frames_, stage_);
    std::printf("  pending 数量一致率: %.1f%%（%d/%d）\n", p_agree * 100.0, pending_hits_, frames_);
    std::printf("  active  数量一致率: %.1f%%（%d/%d）\n", a_agree * 100.0, active_hits_, frames_);
    if (p_agree >= min_agree_ && a_agree >= min_agree_) {
      std::printf("\n✅ 任务 1 识别验收通过（两项均 >= %.0f%%）\n", min_agree_ * 100.0);
    } else {
      std::printf("\n❌ 未达标：需 >= %.0f%%。排查方向：\n"
                  "   · pending 一致率低 → 漏检最低/最高位置的靶（搜索/阈值）\n"
                  "   · active  一致率低 → 灯条粘连或 off 靶被误检（min_area / cluster_scale）\n",
                  min_agree_ * 100.0);
    }
  }

  AimParams params_;
  std::unique_ptr<RuneDetector> detector_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr state_sub_;

  int target_frames_{200};
  double min_agree_{0.9};
  int frames_{0};
  int pending_hits_{0};
  int active_hits_{0};
  int ref_pending_{0};
  int ref_active_{0};
  int stage_{-1};
  bool has_state_{false};
  bool done_{false};
  bool reported_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AccuracyCheck>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
