#include "robomini_vision_cpp/tracker.hpp"

#include <algorithm>
#include <optional>
#include <cmath>
#include <vector>

namespace robomini_vision {

void AimTracker::update(const AimState& state) {
  if (!state.feasible) {
    miss();
    return;
  }
  history_.emplace_back(state.stamp, state.yaw, state.pitch);
  while (history_.size() > 64) history_.pop_front();
  last_ = state;
  has_last_ = true;
  lost_count_ = 0;
  ++locked_count_;
  if (!locked_ && locked_count_ >= std::max(1, cfg_.lock_frames)) locked_ = true;
}

void AimTracker::miss() {
  ++lost_count_;
  if (locked_ && lost_count_ >= std::max(1, cfg_.lost_frames)) {
    locked_ = false;
    locked_count_ = 0;
  }
}

void AimTracker::reset() {
  history_.clear();
  locked_ = false;
  locked_count_ = 0;
  lost_count_ = 0;
  has_last_ = false;
}

std::pair<double, double> AimTracker::rates() const {
  if (history_.size() < 3 || !cfg_.lead_enable) return {0.0, 0.0};

  const double t_end = std::get<0>(history_.back());
  const double window = std::max(1e-3, cfg_.rate_window);

  std::vector<double> ts;
  std::vector<double> ys;
  std::vector<double> ps;
  for (const auto& s : history_) {
    const double t = std::get<0>(s);
    if (t_end - t <= window) {
      ts.push_back(t - t_end);
      ys.push_back(std::get<1>(s));
      ps.push_back(std::get<2>(s));
    }
  }
  if (ts.size() < 3) return {0.0, 0.0};

  double mean_t = 0.0;
  for (double t : ts) mean_t += t;
  mean_t /= static_cast<double>(ts.size());
  double var_t = 0.0;
  for (double t : ts) var_t += (t - mean_t) * (t - mean_t);
  if (var_t < 1e-12) return {0.0, 0.0};

  auto slope = [&](const std::vector<double>& values) {
    double mean_v = 0.0;
    for (double v : values) mean_v += v;
    mean_v /= static_cast<double>(values.size());
    double cov = 0.0;
    for (size_t i = 0; i < ts.size(); ++i) cov += (ts[i] - mean_t) * (values[i] - mean_v);
    double rate = cov / var_t;
    const double limit = cfg_.max_rate;
    return std::max(-limit, std::min(limit, rate));
  };

  return {slope(ys), slope(ps)};
}

std::optional<Prediction> AimTracker::predict(double now) const {
  (void)now;
  if (!has_last_) return std::nullopt;
  const auto r = rates();
  const double lead = cfg_.lead_enable ? cfg_.latency_s : 0.0;
  Prediction p;
  p.yaw = last_.yaw + r.first * lead;
  p.pitch = last_.pitch + r.second * lead;
  p.yaw_rate = r.first;
  p.pitch_rate = r.second;
  p.locked = locked_;
  p.samples = static_cast<int>(history_.size());
  return p;
}

}  // namespace robomini_vision
