#include "robomini_vision_cpp/config.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace robomini_vision {
namespace {

// ------------------------------------------------------------------ 基础工具
std::string trim(const std::string& s) {
  size_t b = 0;
  size_t e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}

std::string strip_comment(const std::string& s) {
  bool in_quote = false;
  for (size_t i = 0; i < s.size(); ++i) {
    const char c = s[i];
    if (c == '"' || c == '\'') in_quote = !in_quote;
    if (c == '#' && !in_quote) return s.substr(0, i);
  }
  return s;
}

std::string unquote(const std::string& raw) {
  const std::string s = trim(raw);
  if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
    return s.substr(1, s.size() - 2);
  }
  return s;
}

// 解析内联数组 "[a, b, c]" -> {"a","b","c"}
std::vector<std::string> split_list(const std::string& raw) {
  std::vector<std::string> out;
  std::string s = trim(raw);
  if (s.size() < 2 || s.front() != '[' || s.back() != ']') return out;
  s = s.substr(1, s.size() - 2);
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) {
    const std::string t = trim(item);
    if (!t.empty()) out.push_back(t);
  }
  return out;
}

// ------------------------------------------------------- 标量赋值（带名字匹配）
bool assign_field(double& dst, const std::string& key, const char* name, const std::string& raw) {
  if (key != name) return false;
  const std::string s = trim(raw);
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || end == s.c_str() || errno != 0 || *end != '\0') {
    std::fprintf(stderr, "[robomini_vision] 参数 %s 的值非法: '%s'，保留原值\n", name, raw.c_str());
    return true;
  }
  dst = v;
  return true;
}

bool assign_field(int& dst, const std::string& key, const char* name, const std::string& raw) {
  if (key != name) return false;
  double v = 0.0;
  if (!assign_field(v, key, name, raw)) return true;
  dst = static_cast<int>(v);
  return true;
}

bool assign_field(bool& dst, const std::string& key, const char* name, const std::string& raw) {
  if (key != name) return false;
  std::string s = trim(raw);
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (s == "true" || s == "yes" || s == "on" || s == "1") {
    dst = true;
  } else if (s == "false" || s == "no" || s == "off" || s == "0") {
    dst = false;
  } else {
    std::fprintf(stderr, "[robomini_vision] 参数 %s 需要 true/false，收到 '%s'，保留原值\n", name, raw.c_str());
  }
  return true;
}

bool assign_field(std::string& dst, const std::string& key, const char* name, const std::string& raw) {
  if (key != name) return false;
  const std::string s = unquote(raw);
  if (!s.empty()) dst = s;
  return true;
}

// 定长数组赋值：元素个数必须一致
template <typename T, size_t N>
bool assign_array_field(std::array<T, N>& dst, const std::vector<std::string>& raw,
                        const char* name, size_t expected = N) {
  if (raw.size() != expected) {
    std::fprintf(stderr, "[robomini_vision] 参数 %s 需要 %zu 个数，收到 %zu 个，保留原值\n",
                 name, expected, raw.size());
    return false;
  }
  std::array<T, N> tmp = dst;
  for (size_t i = 0; i < expected; ++i) {
    errno = 0;
    char* end = nullptr;
    const double v = std::strtod(raw[i].c_str(), &end);
    if (end == raw[i].c_str() || errno != 0) {
      std::fprintf(stderr, "[robomini_vision] 参数 %s[%zu] 非法: '%s'\n", name, i, raw[i].c_str());
      return false;
    }
    tmp[i] = static_cast<T>(v);
  }
  dst = tmp;
  return true;
}

using SectionMap = std::map<std::string, std::string>;

}  // namespace

// ---------------------------------------------------------------------- load
bool AimParams::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    std::fprintf(stderr, "[robomini_vision] 参数文件不存在: %s（用内置默认值）\n", path.c_str());
    return false;
  }

  std::map<std::string, SectionMap> sections;
  SectionMap top;
  std::string current_section;
  std::string line;
  int lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    const std::string raw = strip_comment(line);
    if (trim(raw).empty()) continue;
    const bool nested = !raw.empty() && (raw[0] == ' ' || raw[0] == '\t');
    const std::string s = trim(raw);
    const size_t pos = s.find(':');
    if (pos == std::string::npos) {
      std::fprintf(stderr, "[robomini_vision] 第 %d 行无法解析，已跳过: %s\n", lineno, s.c_str());
      continue;
    }
    const std::string key = trim(s.substr(0, pos));
    const std::string value = trim(s.substr(pos + 1));
    if (!nested) {
      if (value.empty()) {
        current_section = key;
      } else {
        current_section.clear();
        top[key] = value;
      }
    } else if (!current_section.empty()) {
      sections[current_section][key] = value;
    }
  }

  int unknown = 0;
  auto warn_unknown = [&unknown](const char* sect, const std::string& key) {
    ++unknown;
    std::fprintf(stderr, "[robomini_vision] 未知参数 %s.%s，已忽略\n", sect, key.c_str());
  };

  // ---------------------------------------------------------------- camera
  for (const auto& kv : sections["camera"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(camera.width, k, "width", v)) continue;
    if (assign_field(camera.height, k, "height", v)) continue;
    if (assign_field(camera.hfov_deg, k, "hfov_deg", v)) continue;
    if (assign_field(camera.fx, k, "fx", v)) continue;
    if (assign_field(camera.fy, k, "fy", v)) continue;
    if (assign_field(camera.cx, k, "cx", v)) continue;
    if (assign_field(camera.cy, k, "cy", v)) continue;
    if (assign_field(camera.use_camera_info, k, "use_camera_info", v)) continue;
    if (k == "dist") { assign_array_field(camera.dist, split_list(v), "camera.dist"); continue; }
    warn_unknown("camera", k);
  }

  // ----------------------------------------------------------------- mount
  for (const auto& kv : sections["mount"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(mount.yaw_bias, k, "yaw_bias", v)) continue;
    if (assign_field(mount.pitch_bias, k, "pitch_bias", v)) continue;
    if (assign_field(mount.yaw_limit, k, "yaw_limit", v)) continue;
    if (assign_field(mount.pitch_min, k, "pitch_min", v)) continue;
    if (assign_field(mount.pitch_max, k, "pitch_max", v)) continue;
    if (k == "cam_pos") { assign_array_field(mount.cam_pos, split_list(v), "mount.cam_pos"); continue; }
    if (k == "muzzle_pos") { assign_array_field(mount.muzzle_pos, split_list(v), "mount.muzzle_pos"); continue; }
    warn_unknown("mount", k);
  }

  // ---------------------------------------------------------------- target
  for (const auto& kv : sections["target"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(target.bar_half_diag, k, "bar_half_diag", v)) continue;
    if (assign_field(target.plate_size, k, "plate_size", v)) continue;
    warn_unknown("target", k);
  }

  // ---------------------------------------------------------------- detect
  for (const auto& kv : sections["detect"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(detect.team, k, "team", v)) continue;
    if (assign_field(detect.sat_min, k, "sat_min", v)) continue;
    if (assign_field(detect.val_min, k, "val_min", v)) continue;
    if (assign_field(detect.min_area, k, "min_area", v)) continue;
    if (assign_field(detect.max_area, k, "max_area", v)) continue;
    if (assign_field(detect.morph_kernel, k, "morph_kernel", v)) continue;
    if (assign_field(detect.cluster_scale, k, "cluster_scale", v)) continue;
    if (assign_field(detect.cluster_floor_px, k, "cluster_floor_px", v)) continue;
    if (assign_field(detect.square_rtol, k, "square_rtol", v)) continue;
    if (assign_field(detect.min_cluster_area, k, "min_cluster_area", v)) continue;
    if (k == "hue_blue") { assign_array_field(detect.hue_blue, split_list(v), "detect.hue_blue"); continue; }
    if (k == "hue_red_a") { assign_array_field(detect.hue_red_a, split_list(v), "detect.hue_red_a"); continue; }
    if (k == "hue_red_b") { assign_array_field(detect.hue_red_b, split_list(v), "detect.hue_red_b"); continue; }
    if (k == "accept_counts") {
      std::vector<int> counts;
      for (const auto& item : split_list(v)) {
        counts.push_back(static_cast<int>(std::strtod(item.c_str(), nullptr)));
      }
      if (!counts.empty()) detect.accept_counts = counts;
      continue;
    }
    warn_unknown("detect", k);
  }

  // ----------------------------------------------------------------- solve
  for (const auto& kv : sections["solve"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(solve.max_reproj_err, k, "max_reproj_err", v)) continue;
    if (assign_field(solve.lock_frames, k, "lock_frames", v)) continue;
    if (assign_field(solve.lost_frames, k, "lost_frames", v)) continue;
    if (assign_field(solve.angle_lpf_tau, k, "angle_lpf_tau", v)) continue;
    if (assign_field(solve.rate_window, k, "rate_window", v)) continue;
    if (assign_field(solve.latency_s, k, "latency_s", v)) continue;
    if (assign_field(solve.lead_enable, k, "lead_enable", v)) continue;
    if (assign_field(solve.max_rate, k, "max_rate", v)) continue;
    warn_unknown("solve", k);
  }

  // ------------------------------------------------------------- ballistic
  for (const auto& kv : sections["ballistic"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(ballistic.gravity, k, "gravity", v)) continue;
    if (assign_field(ballistic.bullet_speed, k, "bullet_speed", v)) continue;
    if (assign_field(ballistic.drag_k, k, "drag_k", v)) continue;
    if (assign_field(ballistic.max_range, k, "max_range", v)) continue;
    warn_unknown("ballistic", k);
  }

  // ---------------------------------------------------------------- search
  for (const auto& kv : sections["search"]) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(search.enable, k, "enable", v)) continue;
    if (assign_field(search.lost_frames_to_search, k, "lost_frames_to_search", v)) continue;
    if (assign_field(search.pitch, k, "pitch", v)) continue;
    if (assign_field(search.yaw_center, k, "yaw_center", v)) continue;
    if (assign_field(search.yaw_amplitude, k, "yaw_amplitude", v)) continue;
    if (assign_field(search.period_s, k, "period_s", v)) continue;
    warn_unknown("search", k);
  }

  // ------------------------------------------------------------ 顶层标量
  for (const auto& kv : top) {
    const std::string& k = kv.first;
    const std::string& v = kv.second;
    if (assign_field(control_mode_default, k, "control_mode_default", v)) continue;
    if (assign_field(fire_tolerance, k, "fire_tolerance", v)) continue;
    if (assign_field(fire_confirm_frames, k, "fire_confirm_frames", v)) continue;
    if (assign_field(fire_shots, k, "fire_shots", v)) continue;
    if (assign_field(fire_rearm_angle, k, "fire_rearm_angle", v)) continue;
    if (assign_field(publish_debug_image, k, "publish_debug_image", v)) continue;
    warn_unknown("(top)", k);
  }

  if (unknown > 0) {
    std::fprintf(stderr, "[robomini_vision] 共 %d 个未知参数被忽略（不影响运行）\n", unknown);
  }
  return true;
}

void AimParams::dump() const {
  std::printf("team=%s control_mode_default=%d fire_tol=%.4f fire_shots=%d fire_rearm=%.4f\n",
              detect.team.c_str(), control_mode_default, fire_tolerance, fire_shots, fire_rearm_angle);
  std::printf("camera fx=%.2f fy=%.2f cx=%.1f cy=%.1f (%dx%d) use_camera_info=%d\n",
              camera.fx, camera.fy, camera.cx, camera.cy, camera.width, camera.height,
              static_cast<int>(camera.use_camera_info));
  std::printf("mount cam=(%.3f,%.3f,%.3f) muzzle=(%.3f,%.3f,%.3f) bias=(%.4f,%.4f)\n",
              mount.cam_pos[0], mount.cam_pos[1], mount.cam_pos[2],
              mount.muzzle_pos[0], mount.muzzle_pos[1], mount.muzzle_pos[2],
              mount.yaw_bias, mount.pitch_bias);
  std::printf("target bar_half_diag=%.4f plate=%.3f\n", target.bar_half_diag, target.plate_size);
  std::printf("detect hue=[%d,%d] sat=%d val=%d area=[%d,%d] cluster=%.2f/%.1f rtol=%.2f\n",
              detect.hue_blue[0], detect.hue_blue[1], detect.sat_min, detect.val_min,
              detect.min_area, detect.max_area, detect.cluster_scale,
              detect.cluster_floor_px, detect.square_rtol);
  std::printf("solve max_reproj=%.2f lock=%d lost=%d latency=%.3f lead=%d max_rate=%.2f\n",
              solve.max_reproj_err, solve.lock_frames, solve.lost_frames, solve.latency_s,
              static_cast<int>(solve.lead_enable), solve.max_rate);
  std::printf("ballistic g=%.2f v=%.2f drag_k=%.3f max_range=%.2f\n",
              ballistic.gravity, ballistic.bullet_speed, ballistic.drag_k, ballistic.max_range);
  std::printf("search enable=%d lost=%d pitch=%.3f yaw=%.3f±%.3f period=%.1fs\n",
              static_cast<int>(search.enable), search.lost_frames_to_search, search.pitch,
              search.yaw_center, search.yaw_amplitude, search.period_s);
}

}  // namespace robomini_vision
