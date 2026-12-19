// 检测探针：订阅实时相机画面，打印"为什么没认出待激活靶"。
//
// 用法（仿真运行中，另开终端）：
//   ros2 run robomini_vision_cpp detect_probe
//   ros2 run robomini_vision_cpp detect_probe --ros-args -p rate_hz:=1.0 -p save_dir:=/tmp/probe
//
// 每帧打印：掩膜像素数、灯条 blob 数量与面积、聚类结果、被拒绝原因、接受后的灯态。
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <robomini_interfaces/msg/rune_state.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/detector.hpp"
#include "robomini_vision_cpp/param_util.hpp"
#include "robomini_vision_cpp/ros_image.hpp"
#include "robomini_vision_cpp/solver.hpp"

using namespace robomini_vision;

namespace {
std::string list_of_int(const std::vector<int>& v) {
  std::string s;
  for (size_t i = 0; i < v.size(); ++i) s += (i ? "," : "") + std::to_string(v[i]);
  return "[" + s + "]";
}
}  // namespace

class DetectProbe : public rclcpp::Node {
 public:
  DetectProbe() : rclcpp::Node("robomini_detect_probe") {
    const std::string cfg = declare_parameter<std::string>("config_file", "");
    rate_hz_ = std::max(0.2, declare_number_param(*this, "rate_hz", 1.0));
    save_dir_ = declare_parameter<std::string>("save_dir", "");
    params_ = AimParams();
    if (!cfg.empty()) params_.load(cfg);
    detector_ = std::make_unique<RuneDetector>(params_);

    std::printf("=== 检测探针 ===\n");
    params_.dump();
    std::printf("team=%s  阈值: hue_blue=[%d,%d] sat>=%d val>=%d area=[%d,%d] accept=%s\n\n",
                params_.detect.team.c_str(), params_.detect.hue_blue[0],
                params_.detect.hue_blue[1], params_.detect.sat_min, params_.detect.val_min,
                params_.detect.min_area, params_.detect.max_area,
                list_of_int(params_.detect.accept_counts).c_str());

    const auto qos = rclcpp::SensorDataQoS();
    sub_ = create_subscription<sensor_msgs::msg::Image>(
        declare_parameter<std::string>("image_topic", "/camera/image_raw"), qos,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });

    // 仅用于对照的裁判真值（判决路径不使用；比赛代码里也禁止订阅）
    state_sub_ = create_subscription<robomini_interfaces::msg::RuneState>(
        declare_parameter<std::string>("state_topic", "/rune/state"), 20,
        [this](robomini_interfaces::msg::RuneState::ConstSharedPtr msg) {
          stage_ = static_cast<int>(msg->stage);
          targets_.assign(msg->targets.begin(), msg->targets.end());
          angles_.assign(msg->target_angles.begin(), msg->target_angles.end());
          score_ = msg->score;
          has_state_ = true;
        });
  }

 private:
  double wall_s() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    const double now = wall_s();
    if (now - last_ < 1.0 / rate_hz_) return;
    last_ = now;
    ++frame_;

    cv::Mat frame;
    try {
      frame = image_msg_to_bgr(*msg);
    } catch (const std::exception& e) {
      std::printf("[帧 %d] 解码失败: %s\n", frame_, e.what());
      return;
    }
    const cv::Mat mask = detector_->build_mask(frame);
    const auto blobs = detector_->find_blobs(mask);
    const auto clusters = detector_->cluster(blobs);
    const DetectResult detect = detector_->detect(frame);

    std::printf("[帧 %d] %dx%d  掩膜像素=%d  blob=%zu  簇=%zu  接受靶板=%zu\n", frame_,
                frame.cols, frame.rows, cv::countNonZero(mask), blobs.size(), clusters.size(),
                detect.plates.size());

    if (blobs.empty()) {
      std::printf("    ⚠️ 一个灯条 blob 都没有 → 阈值问题：sat_min=%d val_min=%d 建议各降 20；"
                  "或阵营颜色不对（team=%s，仿真 side 是否一致？）\n",
                  params_.detect.sat_min, params_.detect.val_min, params_.detect.team.c_str());
    } else {
      std::printf("    blob 面积: ");
      for (size_t i = 0; i < std::min<size_t>(blobs.size(), 12); ++i) {
        std::printf("%.0f(%.0fx%.0f) ", blobs[i].area, blobs[i].width, blobs[i].height);
      }
      std::printf("\n");
      std::printf("    簇大小: ");
      for (const auto& c : clusters) std::printf("%zu ", c.size());
      std::printf("   (只接受 %s 根)\n", list_of_int(params_.detect.accept_counts).c_str());
    }

    if (detect.plates.empty()) {
      if (!clusters.empty()) {
        std::printf("    ⚠️ 有簇但都被拒 → 多半是簇大小不在 %s 内，或 4 根灯条的共圆度不达标"
                    "（square_rtol=%.2f）\n",
                    list_of_int(params_.detect.accept_counts).c_str(), params_.detect.square_rtol);
      }
    } else {
      for (const auto& plate : detect.plates) {
        std::printf("    靶板: %s  灯条=%zu  中心=(%.1f,%.1f)  面积=%.0f  共圆rtol=%.3f\n",
                    plate.state_name().c_str(), plate.blobs.size(), plate.cx, plate.cy,
                    plate.area(), plate.radial_rtol);
      }
    }

    if (has_state_) {
      std::printf("    [对照] stage=%d score=%d targets=", stage_, score_);
      for (const auto& s : targets_) std::printf("%s ", s.c_str());
      int pending_idx = -1;
      for (size_t i = 0; i < targets_.size(); ++i) {
        if (targets_[i] == "pending") pending_idx = static_cast<int>(i);
      }
      std::printf("\n");
      if (pending_idx < 0) {
        std::printf("    [对照] 裁判侧当前**没有 pending 靶** → 不是识别问题\n");
      } else {
        const double deg = angles_[pending_idx] * 180.0 / 3.14159265358979323846;
        std::printf("    [对照] pending 靶 index=%d 极角 %.1f°（X-Z 平面）→ "
                    "该靶应位于画面%s\n",
                    pending_idx, deg,
                    detect.found() ? "内（识别已找到）"
                                   : "内但没识别到，或云台朝向偏了导致它出画面");
      }
    } else {
      std::printf("    [对照] 未收到 /rune/state（仿真侧裁判节点没起？）\n");
    }

    if (!detect.found()) {
      std::printf("    ❌ 没有 pending 靶 —— 结合上面的 [对照] 判断：\n"
                  "        · 裁判无 pending → 机关状态问题，等待/重置 \n"
                  "        · 裁判有 pending 但画面找不到 → 云台朝向偏了（丢目标后没有搜索）\n");
    } else {
      const CameraIntrinsics intr = CameraIntrinsics::from_params(params_.camera);
      PnpDiag diag;
      const auto pose = solve_plate_pose(detect.pending()->ordered, params_, intr, &diag);
      if (pose.has_value()) {
        std::printf("    ✅ pending 靶 PnP 成功: 距离 %.3f m, 重投影 %.3f px\n", pose->distance,
                    pose->reproj_err);
      } else {
        std::printf("    ❌ pending 靶 PnP 失败: %s\n", diag.reason.c_str());
      }
    }

    if (!save_dir_.empty()) {
      static bool made = false;
      if (!made) {
        system(("mkdir -p '" + save_dir_ + "'").c_str());
        made = true;
      }
      char stem[64];
      std::snprintf(stem, sizeof(stem), "%s/probe_%03d", save_dir_.c_str(), frame_);
      cv::imwrite(std::string(stem) + "_raw.png", frame);
      cv::imwrite(std::string(stem) + "_mask.png", mask);
      std::printf("    已存图: %s_raw.png / %s_mask.png\n", stem, stem);
    }
    std::printf("\n");
    std::fflush(stdout);
  }

  AimParams params_;
  std::unique_ptr<RuneDetector> detector_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  double rate_hz_{1.0};
  double last_{0.0};
  int frame_{0};
  std::string save_dir_;

  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr state_sub_;
  bool has_state_{false};
  int stage_{-1};
  int score_{0};
  std::vector<std::string> targets_;
  std::vector<double> angles_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DetectProbe>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
