// 任务 4 过程记录器：逐发记录命中、逐阶段统计得分，并落成 CSV。
//
// 订阅：/rune/state（阶段与分数）、/rune/hit（每次命中）、/score（总分/各模式命中数）
// 产出：<csv_dir>/task4_hits.csv     每次命中一行
//       <csv_dir>/task4_stages.csv   每个阶段一行（起止分、命中数、用时）
//       <csv_dir>/task4_summary.txt  退出时的汇总（同时打印到终端）
//
// 用法（仿真 + 视觉开火中）：
//   ros2 run robomini_vision_cpp stage_logger --ros-args -p csv_dir:=$HOME/rune_evidence
//   跑完 Ctrl+C → 打印分阶段汇总表。
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <robomini_interfaces/msg/rune_hit.hpp>
#include <robomini_interfaces/msg/rune_state.hpp>
#include <robomini_interfaces/msg/score_board.hpp>

#include "robomini_vision_cpp/param_util.hpp"

using namespace robomini_vision;

namespace {
const char* stage_name(int stage) {
  switch (stage) {
    case 0: return "fixed";
    case 1: return "random_fixed";
    case 2: return "small";
    case 3: return "big";
    default: return "unknown";
  }
}
}  // namespace

class StageLogger : public rclcpp::Node {
 public:
  StageLogger() : rclcpp::Node("robomini_stage_logger") {
    csv_dir_ = declare_parameter<std::string>("csv_dir", ".");
    if (system(("mkdir -p '" + csv_dir_ + "'").c_str()) != 0) {
      RCLCPP_WARN(get_logger(), "无法创建目录 %s", csv_dir_.c_str());
    }
    hits_csv_.open(csv_dir_ + "/task4_hits.csv", std::ios::out | std::ios::trunc);
    hits_csv_ << "wall_s,sim_time,target,valid,score,was_pending,ball,speed,stage\n";

    state_sub_ = create_subscription<robomini_interfaces::msg::RuneState>(
        "/rune/state", 20, [this](robomini_interfaces::msg::RuneState::ConstSharedPtr m) { on_state(m); });
    hit_sub_ = create_subscription<robomini_interfaces::msg::RuneHit>(
        "/rune/hit", 20, [this](robomini_interfaces::msg::RuneHit::ConstSharedPtr m) { on_hit(m); });
    score_sub_ = create_subscription<robomini_interfaces::msg::ScoreBoard>(
        "/score", 20, [this](robomini_interfaces::msg::ScoreBoard::ConstSharedPtr m) { on_score(m); });

    std::printf("=== 任务 4 记录器 ===\nCSV 输出目录: %s\n"
                "记录中……（Ctrl+C 结束并打印分阶段汇总）\n\n",
                csv_dir_.c_str());
    std::fflush(stdout);
  }

  ~StageLogger() override { finish(); }

 private:
  double wall_s() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void on_state(const robomini_interfaces::msg::RuneState::ConstSharedPtr& msg) {
    const int stage = static_cast<int>(msg->stage);
    current_score_ = msg->score;
    if (stage != stage_) {
      if (stage_ >= 0) close_stage();
      stage_ = stage;
      stage_first_score_ = msg->score;
      stage_hits_ = 0;
      stage_valid_ = 0;
      stage_start_wall_ = wall_s();
      std::printf("── 进入阶段 %d (%s)，起始分 %d ──\n", stage, stage_name(stage), msg->score);
      std::fflush(stdout);
    }
  }

  void on_hit(const robomini_interfaces::msg::RuneHit::ConstSharedPtr& msg) {
    ++total_shots_;
    ++stage_hits_;
    if (msg->valid) {
      ++stage_valid_;
      ++total_valid_;
    }
    const double sim_t =
        static_cast<double>(msg->stamp.sec) + static_cast<double>(msg->stamp.nanosec) * 1e-9;
    hits_csv_ << wall_s() << "," << sim_t << "," << static_cast<int>(msg->target) << ","
              << (msg->valid ? 1 : 0) << "," << msg->score << "," << (msg->was_pending ? 1 : 0)
              << "," << msg->ball << "," << msg->speed << "," << stage_ << "\n";
    hits_csv_.flush();

    std::printf("  命中: 靶%d %s %+d 分", static_cast<int>(msg->target), msg->valid ? "有效" : "无效",
                msg->score);
    if (!msg->was_pending) std::printf("（非待激活靶）");
    if (!msg->ball.empty()) std::printf(" ball=%s", msg->ball.c_str());
    std::printf("\n");
    std::fflush(stdout);
  }

  void on_score(const robomini_interfaces::msg::ScoreBoard::ConstSharedPtr& msg) {
    total_score_ = msg->total;
    penalty_ = msg->penalty;
    balls_fired_ = msg->balls_fired;
    for (size_t i = 0; i < msg->mode_hits.size(); ++i) mode_hits_[i] = msg->mode_hits[i];
  }

  void close_stage() {
    if (stage_ < 0) return;
    const int gain = total_score_ - stage_first_score_;
    std::ostringstream row;
    row << stage_ << "," << stage_name(stage_) << "," << stage_first_score_ << "," << total_score_
        << "," << gain << "," << stage_hits_ << "," << stage_valid_ << ","
        << (wall_s() - stage_start_wall_) << "\n";
    stage_rows_.push_back(row.str());
    std::printf("── 阶段 %d (%s) 小结：%d → %d（%+d 分），命中事件 %d（有效 %d）──\n", stage_,
                stage_name(stage_), stage_first_score_, total_score_, gain, stage_hits_,
                stage_valid_);
    std::fflush(stdout);
    stage_ = -2;  // 已关闭，避免重复
  }

  void finish() {
    if (finished_) return;
    finished_ = true;
    if (stage_ >= 0) close_stage();
    if (hits_csv_.is_open()) hits_csv_.close();

    std::ofstream stages_csv(csv_dir_ + "/task4_stages.csv", std::ios::out | std::ios::trunc);
    stages_csv << "stage,stage_name,score_start,score_end,score_gain,hits,valid_hits,duration_s\n";
    for (const auto& row : stage_rows_) stages_csv << row;
    stages_csv.close();

    std::ostringstream summary;
    summary << "=== 任务 4 汇总 ===\n";
    summary << "命中事件 " << total_shots_ << " 次（有效 " << total_valid_ << "），总分 "
            << total_score_ << "，扣分 " << penalty_ << "，发球 " << balls_fired_ << "\n";
    summary << "各模式命中数: fixed=" << mode_hits_[0] << " random_fixed=" << mode_hits_[1]
            << " small=" << mode_hits_[2] << " big=" << mode_hits_[3] << "\n";
    for (const auto& row : stage_rows_) summary << "  stage " << row;
    std::printf("\n%s", summary.str().c_str());
    std::fflush(stdout);

    std::ofstream out(csv_dir_ + "/task4_summary.txt", std::ios::out | std::ios::trunc);
    out << summary.str();
    out << "\nCSV: " << csv_dir_ << "/task4_hits.csv  " << csv_dir_ << "/task4_stages.csv\n";
  }

  std::string csv_dir_;
  std::ofstream hits_csv_;
  std::vector<std::string> stage_rows_;

  int stage_{-1};
  int stage_first_score_{0};
  int stage_hits_{0};
  int stage_valid_{0};
  double stage_start_wall_{0.0};
  int current_score_{0};

  int total_shots_{0};
  int total_valid_{0};
  int total_score_{0};
  int penalty_{0};
  uint32_t balls_fired_{0};
  std::array<int32_t, 4> mode_hits_{{0, 0, 0, 0}};
  bool finished_{false};

  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr state_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::RuneHit>::SharedPtr hit_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::ScoreBoard>::SharedPtr score_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<StageLogger>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
