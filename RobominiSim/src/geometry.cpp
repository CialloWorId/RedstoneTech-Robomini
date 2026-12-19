#include "robomini_vision_cpp/geometry.hpp"

#include <cmath>
#include <array>
#include <optional>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include <map>
#include <tuple>

namespace robomini_vision {

// ------------------------------------------------------------------ 向量/矩阵
Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
Vec3 operator*(const Vec3& a, double s) { return Vec3(a.x * s, a.y * s, a.z * s); }
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

Vec3 Mat3::operator*(const Vec3& v) const {
  return Vec3(m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
              m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
              m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
}

Mat3 Mat3::operator*(const Mat3& o) const {
  Mat3 r;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] + m[i][2] * o.m[2][j];
    }
  }
  return r;
}

Mat3 Mat3::transposed() const {
  Mat3 r;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) r.m[i][j] = m[j][i];
  }
  return r;
}

Mat3 rot_x(double a) {
  Mat3 r;
  const double c = std::cos(a), s = std::sin(a);
  r.m[0][0] = 1; r.m[0][1] = 0;  r.m[0][2] = 0;
  r.m[1][0] = 0; r.m[1][1] = c;  r.m[1][2] = -s;
  r.m[2][0] = 0; r.m[2][1] = s;  r.m[2][2] = c;
  return r;
}

Mat3 rot_y(double a) {
  Mat3 r;
  const double c = std::cos(a), s = std::sin(a);
  r.m[0][0] = c;  r.m[0][1] = 0; r.m[0][2] = s;
  r.m[1][0] = 0;  r.m[1][1] = 1; r.m[1][2] = 0;
  r.m[2][0] = -s; r.m[2][1] = 0; r.m[2][2] = c;
  return r;
}

Mat3 rot_z(double a) {
  Mat3 r;
  const double c = std::cos(a), s = std::sin(a);
  r.m[0][0] = c;  r.m[0][1] = -s; r.m[0][2] = 0;
  r.m[1][0] = s;  r.m[1][1] = c;  r.m[1][2] = 0;
  r.m[2][0] = 0;  r.m[2][1] = 0;  r.m[2][2] = 1;
  return r;
}

Mat3 rpy_to_matrix(double roll, double pitch, double yaw) {
  return rot_z(yaw) * rot_y(pitch) * rot_x(roll);
}

Mat3 quat_wxyz_to_matrix(const std::array<double, 4>& q) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  if (n < 1e-9) return Mat3();
  w /= n; x /= n; y /= n; z /= n;
  Mat3 r;
  r.m[0][0] = 1 - 2 * (y * y + z * z);
  r.m[0][1] = 2 * (x * y - w * z);
  r.m[0][2] = 2 * (x * z + w * y);
  r.m[1][0] = 2 * (x * y + w * z);
  r.m[1][1] = 1 - 2 * (x * x + z * z);
  r.m[1][2] = 2 * (y * z - w * x);
  r.m[2][0] = 2 * (x * z - w * y);
  r.m[2][1] = 2 * (y * z + w * x);
  r.m[2][2] = 1 - 2 * (x * x + y * y);
  return r;
}

double clamp(double v, double low, double high) { return v < low ? low : (v > high ? high : v); }

// ------------------------------------------------------ 相机 <-> pitch_link
namespace {

Mat3 R_PITCH_FROM_CV() {
  Mat3 r;
  r.m[0][0] = 1; r.m[0][1] = 0;  r.m[0][2] = 0;
  r.m[1][0] = 0; r.m[1][1] = 0;  r.m[1][2] = 1;
  r.m[2][0] = 0; r.m[2][1] = -1; r.m[2][2] = 0;
  return r;
}

Vec3 as_vec(const std::array<double, 3>& a) { return Vec3(a[0], a[1], a[2]); }

}  // namespace

Vec3 cv_to_pitch(const Vec3& p_cv, const MountParams& mount) {
  return R_PITCH_FROM_CV() * p_cv + as_vec(mount.cam_pos);
}

Vec3 pitch_to_cv(const Vec3& p_pitch, const MountParams& mount) {
  return R_PITCH_FROM_CV().transposed() * (p_pitch - as_vec(mount.cam_pos));
}

// ------------------------------------------------------ pitch_link <-> world
Vec3 pitch_pose_to_world(const Vec3& p_pitch, double yaw, double pitch) {
  return (rot_z(yaw) * rot_x(pitch)) * p_pitch;
}

Vec3 world_to_pitch_pose(const Vec3& p_world, double yaw, double pitch) {
  const Mat3 r = rot_z(yaw) * rot_x(pitch);
  return r.transposed() * p_world;
}

// ------------------------------------------------------------------ 弹道
namespace {

// 真空中低伸解
std::optional<double> ballistic_vacuum(double d, double h, double v, double g) {
  if (d <= 1e-6) return std::nullopt;
  const double v2 = v * v;
  const double disc = v2 * v2 - g * (g * d * d + 2.0 * h * v2);
  if (disc < 0.0) return std::nullopt;
  return std::atan2(v2 - std::sqrt(disc), g * d);
}

// 二次阻力下以 elev 发射，在水平距离 d 处的高度；打不到返回 false
bool drag_vertical_at_range(double d, double h, double v, double elev, double g, double k,
                            double& out) {
  (void)h;
  double x = 0.0, y = 0.0;
  double vx = v * std::cos(elev);
  double vy = v * std::sin(elev);
  const double dt = 2.0e-3;
  for (int step = 0; step < 6000; ++step) {
    const double speed = std::hypot(vx, vy);
    const double ax = -k * speed * vx;
    const double ay = -g - k * speed * vy;

    const double vx2 = vx + 0.5 * dt * ax, vy2 = vy + 0.5 * dt * ay;
    const double s2 = std::hypot(vx2, vy2);
    const double ax2 = -k * s2 * vx2, ay2 = -g - k * s2 * vy2;

    const double vx3 = vx + 0.5 * dt * ax2, vy3 = vy + 0.5 * dt * ay2;
    const double s3 = std::hypot(vx3, vy3);
    const double ax3 = -k * s3 * vx3, ay3 = -g - k * s3 * vy3;

    const double vx4 = vx + dt * ax3, vy4 = vy + dt * ay3;
    const double s4 = std::hypot(vx4, vy4);
    const double ax4 = -k * s4 * vx4, ay4 = -g - k * s4 * vy4;

    const double nx = x + dt / 6.0 * (vx + 2 * vx2 + 2 * vx3 + vx4);
    const double ny = y + dt / 6.0 * (vy + 2 * vy2 + 2 * vy3 + vy4);
    if (nx >= d) {
      const double span = nx - x;
      const double frac = span < 1e-12 ? 0.0 : (d - x) / span;
      out = y + frac * (ny - y);
      return true;
    }
    x = nx;
    y = ny;
    vx += dt / 6.0 * (ax + 2 * ax2 + 2 * ax3 + ax4);
    vy += dt / 6.0 * (ay + 2 * ay2 + 2 * ay3 + ay4);
    if (y < -20.0) return false;  // 先落地，够不到 d
  }
  return false;
}

// 阻力模型：网格扫描找低伸解的符号变化区间，再二分。
// 不能直接对 [-20°, 75°] 二分：阻力下 y(θ) 不单调（大仰角反而打不到）。
std::optional<double> ballistic_drag(double d, double h, double v, double g, double k) {
  if (d <= 1e-3 || v <= 1e-3) return std::nullopt;
  bool have_prev = false;
  double prev_elev = 0.0, prev_val = 0.0;
  for (int deg = -20; deg <= 85; ++deg) {
    const double elev = deg * M_PI / 180.0;
    double y = 0.0;
    if (!drag_vertical_at_range(d, h, v, elev, g, k, y)) {
      have_prev = false;
      continue;
    }
    const double cur = y - h;
    if (have_prev && prev_val <= 0.0 && cur >= 0.0) {
      double lo = prev_elev, hi = elev;
      for (int it = 0; it < 40; ++it) {
        const double mid = 0.5 * (lo + hi);
        double y_mid = 0.0;
        if (!drag_vertical_at_range(d, h, v, mid, g, k, y_mid)) {
          lo = mid;
          continue;
        }
        if (y_mid - h >= 0.0) {
          hi = mid;
        } else {
          lo = mid;
        }
        if (hi - lo < 1e-6) break;
      }
      return 0.5 * (lo + hi);
    }
    have_prev = true;
    prev_elev = elev;
    prev_val = cur;
  }
  return std::nullopt;
}

// 缓存：60 Hz 调用下同一 (d,h,v,k) 会反复出现
const std::optional<double>& drag_cached(double d, double h, double v, double g, double k) {
  static std::map<std::tuple<int, int, int, int>, std::optional<double>> cache;
  const int kd = static_cast<int>(std::lround(d * 100.0));
  const int kh = static_cast<int>(std::lround(h * 100.0));
  const int kv = static_cast<int>(std::lround(v * 10.0));
  const int kk = static_cast<int>(std::lround(k * 1000.0));
  const auto key = std::make_tuple(kd, kh, kv, kk);
  auto it = cache.find(key);
  if (it == cache.end()) {
    if (cache.size() > 4096) cache.clear();
    it = cache.emplace(key, ballistic_drag(kd / 100.0, kh / 100.0, kv / 10.0, g, kk / 1000.0)).first;
  }
  return it->second;
}

}  // namespace

std::optional<double> ballistic_elevation(double d, double h, double v, const BallisticParams& cfg) {
  if (d <= 1e-3 || v <= 1e-3) return std::nullopt;
  if (d > cfg.max_range) return std::nullopt;
  if (cfg.drag_k <= 0.0) return ballistic_vacuum(d, h, v, cfg.gravity);
  return drag_cached(d, h, v, cfg.gravity, cfg.drag_k);
}

// -------------------------------------------------------------- 转角解算
AimSolution solve_aim(const Vec3& p_target_pitch, double yaw_now, double pitch_now,
                      const AimParams& params, double bullet_speed) {
  AimSolution out;
  const MountParams& mount = params.mount;
  const double v_bullet = bullet_speed > 1e-3 ? bullet_speed : params.ballistic.bullet_speed;

  const Vec3 p_world = pitch_pose_to_world(p_target_pitch, yaw_now, pitch_now);
  const double horiz = std::hypot(p_world.x, p_world.y);
  if (horiz < 1e-3) {
    out.yaw = yaw_now;
    out.pitch = pitch_now;
    out.feasible = false;
    out.reason = "目标在自身正上方/下方，无法定向";
    return out;
  }

  double yaw_s = std::atan2(-p_world.x, p_world.y);
  double pitch_s = std::atan2(p_world.z, horiz);
  const Vec3 muzzle = as_vec(mount.muzzle_pos);
  double distance = norm(p_world);

  for (int iter = 0; iter < 4; ++iter) {
    const Vec3 muzzle_w = (rot_z(yaw_s) * rot_x(pitch_s)) * muzzle;
    const double dx = p_world.x - muzzle_w.x;
    const double dy = p_world.y - muzzle_w.y;
    const double dz = p_world.z - muzzle_w.z;
    const double d = std::hypot(dx, dy);
    yaw_s = std::atan2(-dx, dy);
    const auto elev = ballistic_elevation(d, dz, v_bullet, params.ballistic);
    if (!elev.has_value()) {
      out.yaw = yaw_s;
      out.pitch = clamp(pitch_s, mount.pitch_min, mount.pitch_max);
      out.distance = d;
      out.feasible = false;
      out.reason = "弹道无解（超出射程或弹速不足）";
      return out;
    }
    pitch_s = clamp(*elev, mount.pitch_min, mount.pitch_max);
    distance = std::hypot(d, dz);
  }

  out.yaw = clamp(yaw_s + mount.yaw_bias, -mount.yaw_limit, mount.yaw_limit);
  out.pitch = clamp(pitch_s + mount.pitch_bias, mount.pitch_min, mount.pitch_max);
  out.distance = distance;
  out.feasible = true;
  out.reason.clear();
  return out;
}

double angle_error(double yaw_a, double pitch_a, double yaw_b, double pitch_b) {
  return std::hypot(yaw_a - yaw_b, pitch_a - pitch_b);
}

}  // namespace robomini_vision
