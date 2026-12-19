// 参数定义 + 极简 YAML 读取（只支持 config/aim_params.yaml 用到的子集）。
//
// 为什么不用 yaml-cpp：为了让本包在**没有额外依赖**的情况下一次编译通过。
// 我们的参数文件只有"两级 section + 标量/内联数组"，自己解析 100 行足够，
// 且解析失败会明确报错（不会静默用默认值）。
#pragma once

#include <array>
#include <string>
#include <vector>

namespace robomini_vision {

struct CameraParams {
  int width{1280};
  int height{720};
  double hfov_deg{60.0};
  double fx{1108.51};
  double fy{1108.51};
  double cx{640.0};
  double cy{360.0};
  std::array<double, 5> dist{{0.0, 0.0, 0.0, 0.0, 0.0}};
  bool use_camera_info{true};
};

struct MountParams {
  // 相机光心在 pitch_link 系下的位置 (m)，来自 launcher/model.sdf
  std::array<double, 3> cam_pos{{0.0, 0.036, 0.075}};
  // 枪口在 pitch_link 系下的位置 (m)，来自 muzzle_link
  std::array<double, 3> muzzle_pos{{0.0, 0.095, 0.0}};
  double yaw_bias{0.0};
  double pitch_bias{0.0};
  double yaw_limit{1.570796};
  double pitch_min{-0.174533};
  double pitch_max{0.785398};
};

struct TargetParams {
  double bar_half_diag{0.0475};  // 4 根灯条中心到靶心距离
  double plate_size{0.195};
};

struct DetectParams {
  std::string team{"blue"};
  std::array<int, 2> hue_blue{{95, 135}};
  std::array<int, 2> hue_red_a{{0, 12}};
  std::array<int, 2> hue_red_b{{168, 180}};
  int sat_min{90};
  int val_min{70};
  int min_area{18};
  int max_area{12000};
  int morph_kernel{3};
  double cluster_scale{3.2};
  double cluster_floor_px{26.0};
  std::vector<int> accept_counts{2, 4};
  double square_rtol{0.35};
  int min_cluster_area{40};
};

struct SolveParams {
  double max_reproj_err{4.0};
  int lock_frames{3};
  int lost_frames{8};
  double angle_lpf_tau{0.02};
  double rate_window{0.12};
  double latency_s{0.09};
  bool lead_enable{true};
  double max_rate{8.0};
};

struct BallisticParams {
  double gravity{9.81};
  double bullet_speed{12.0};
  double drag_k{0.0};
  double max_range{8.0};
};

//: 丢目标后的搜索/重捕获行为
struct SearchParams {
  bool enable{true};
  //: 连续多少帧没检出待激活靶后开始搜索（10 Hz 下 1 s ≈ 10 帧）
  int lost_frames_to_search{10};
  //: 搜索时的俯仰角（rad）：取"圆环中心"的视线仰角，保证 5 个靶全部进画面
  double pitch{0.22};
  //: 搜索偏航的摆动中心与幅度（rad）
  double yaw_center{0.0};
  double yaw_amplitude{0.55};
  //: 来回一个周期的时间（s）
  double period_s{3.0};
};

struct AimParams {
  CameraParams camera;
  MountParams mount;
  TargetParams target;
  DetectParams detect;
  SolveParams solve;
  BallisticParams ballistic;
  SearchParams search;

  int control_mode_default{1};   // 0 不动 / 1 对准 / 2 开火
  double fire_tolerance{0.012};
  int fire_confirm_frames{3};
  int fire_shots{1};
  double fire_rearm_angle{0.05};
  bool publish_debug_image{true};

  // 从 YAML 载入；文件不存在时返回 false 并保留默认值
  bool load(const std::string& path);
  void dump() const;  // 打印解析结果，便于核对
};

}  // namespace robomini_vision
