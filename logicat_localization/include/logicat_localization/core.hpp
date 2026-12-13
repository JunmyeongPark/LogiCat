// Pure logic of the localization helpers (no ROS), ported from yawcomp_localization_kit/tools/*.py so the nodes
// behave the same:
//   ImuOdom      imu_odom.py ImuOdom: heading from the gyro, distance from the wheels
//   YawComp      imu_odom.py YawComp: psi = psi_gyro + delta, delta from the LiDAR wall direction or from AMCL
//   wall_angle   yaw_compensation_node.py wall_angle / lidar_yaw
//   ScanThrottle scan_throttle.py: pass scans on at a fixed average rate
//   SelfBox      scan_self_filter.py: drop LiDAR points inside the robot box
#pragma once

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace logicat_localization
{

constexpr double kPi = 3.14159265358979323846;

// imu_odom.py wrap(): atan2 form
inline double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
// yaw_compensation_node.py wrap(): modulo form, range [-pi, pi)
inline double wrap_mod(double a)
{
  double r = std::fmod(a + kPi, 2 * kPi);
  if (r < 0) {r += 2 * kPi;}
  return r - kPi;
}
inline double quat_yaw(double x, double y, double z, double w)
{
  return std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}
inline double deg2rad(double d) {return d * kPi / 180.0;}

// ---- ImuOdom ---------------------------------------------------------------------------------------------------
class ImuOdom
{
public:
  // The bias is updated only after the wheels have stood still for bias_hold s and while the gyro reads less than
  // bias_max_rate off the bias (2026-12-12): the stillness comes from the last wheel sample, which is late at the
  // start of a turn (and early at its end), so the turn rate itself went into the bias, a few degrees per turn,
  // always as less rotation.
  explicit ImuOdom(double bias_time = 2.0, double gain = 1.0, double still_v = 0.002, double still_w = 0.005,
    double bias_alpha = 0.01, double bias_hold = 0.5, double bias_max_rate = 0.02)
  : bias_time_(bias_time), still_v_(still_v), still_w_(still_w), alpha_(bias_alpha), gain_(gain),
    hold_(bias_hold), max_rate_(bias_max_rate) {}

  bool ready() const {return bias_.has_value() && psi_.has_value();}

  void imu(double t, double wz)
  {
    if (!t_first_) {t_first_ = t;}
    // bias from the gyro while the wheels stand still: first bias_time s, then a slow average (see the constructor)
    const bool settled = still_ && (!still_since_ || t - *still_since_ >= hold_);
    if (settled) {
      if (!bias_) {
        bias_sum_ += wz;
        ++bias_n_;
        if (t - *t_first_ >= bias_time_ && bias_n_ > 20) {bias_ = bias_sum_ / bias_n_;}
      } else if (std::fabs(wz - *bias_) < max_rate_) {
        *bias_ += alpha_ * (wz - *bias_);
      }
    }
    if (!bias_ || !psi_) {
      t_imu_ = t;
      return;
    }
    if (t_imu_ && t > *t_imu_) {
      wz_ = gain_ * (wz - *bias_);
      *psi_ += wz_ * (t - *t_imu_);
    }
    t_imu_ = t;
    hist_.emplace_back(t, *psi_);
    if (hist_.size() > 400) {hist_.pop_front();}
  }

  // gyro heading at time t, linear between the two samples around it (clamped at the ends)
  double psi_at(double t) const
  {
    if (hist_.empty()) {return psi_.value_or(0.0);}
    auto it = std::lower_bound(hist_.begin(), hist_.end(), t,
        [](const std::pair<double, double> & h, double v) {return h.first < v;});
    if (it == hist_.begin()) {return hist_.front().second;}
    if (it == hist_.end()) {return hist_.back().second;}
    const auto & b = *it;
    const auto & a = *(it - 1);
    return a.second + (b.second - a.second) * (t - a.first) / std::max(b.first - a.first, 1e-9);
  }

  // one wheel odometry sample; true when the pose was advanced
  bool wheel_step(double t, double x, double y, double yaw, double v, double w)
  {
    const bool still = std::fabs(v) < still_v_ && std::fabs(w) < still_w_;
    if (still && (!still_ || !still_since_)) {
      still_since_ = t;   // first still sample after moving (or the very first one)
    }
    still_ = still;
    if (!have_wheel_) {
      have_wheel_ = true;
      wx_ = x; wy_ = y; wyaw_ = yaw;
      x_ = x; y_ = y; psi_ = yaw; psi_prev_ = yaw;
      hist_.clear();
      return false;
    }
    const double px = wx_, py = wy_, pyaw = wyaw_;
    wx_ = x; wy_ = y; wyaw_ = yaw;
    if (!ready()) {
      x_ = x; y_ = y; psi_ = yaw; psi_prev_ = yaw;
      return false;
    }
    const double dx = x - px, dy = y - py;
    const double mid_w = pyaw + 0.5 * wrap(yaw - pyaw);
    const double ds = dx * std::cos(mid_w) + dy * std::sin(mid_w);     // forward step of the wheels
    const double dl = -dx * std::sin(mid_w) + dy * std::cos(mid_w);    // sideways (about 0)
    const double psi = psi_at(t) + yaw_offset;
    const double mid = psi_prev_ + 0.5 * (psi - psi_prev_);
    x_ += ds * std::cos(mid) - dl * std::sin(mid);
    y_ += ds * std::sin(mid) + dl * std::cos(mid);
    psi_prev_ = psi;
    return true;
  }

  double x() const {return x_;}
  double y() const {return y_;}
  double yaw() const {return wrap(psi_prev_);}
  double wz() const {return wz_;}
  std::optional<double> bias() const {return bias_;}
  bool have_wheel() const {return have_wheel_;}
  double wheel_x() const {return wx_;}
  double wheel_y() const {return wy_;}
  double wheel_yaw() const {return wyaw_;}

  double yaw_offset = 0.0;   // yaw_compensation delta (psi = psi_gyro + delta)

private:
  double bias_time_, still_v_, still_w_, alpha_, gain_, hold_, max_rate_;
  std::optional<double> bias_, psi_, t_imu_, t_first_, still_since_;
  double bias_sum_ = 0.0;
  int bias_n_ = 0;
  std::deque<std::pair<double, double>> hist_;   // (t, psi) for interpolation at wheel / scan stamps
  bool have_wheel_ = false, still_ = true;
  double wx_ = 0, wy_ = 0, wyaw_ = 0, x_ = 0, y_ = 0, psi_prev_ = 0, wz_ = 0;
};

// ---- wall direction from a scan ------------------------------------------------------------------------------
struct WallParams
{
  double scan_min_range = 0.05, scan_max_range = 3.5;   // m
  double segment_min = 0.02, segment_max = 0.15;        // m
  double wall_tolerance = deg2rad(8.0);
};

struct Wall
{
  bool ok = false;
  double angle = 0.0;     // wall direction seen from the robot, -45..45 deg [rad]
  double quality = 0.0;   // 1 = every segment parallel to a wall
};

// Segments from beam i to i+4 (beam i+2 must be valid too); angles x4 -> mean -> /4 is the wall direction (walls at
// 0/90 deg); segments more than wall_tolerance off it are dropped and the mean is taken again.
template<class Ranges>
Wall wall_angle(const Ranges & ranges, double angle_min, double angle_increment, double range_min, double range_max,
  double rotation_per_beam = 0.0, const WallParams & p = WallParams())
{
  const size_t n = ranges.size();
  Wall out;
  if (n < 5) {return out;}
  std::vector<double> x(n), y(n);
  std::vector<char> valid(n);
  const double rmin = std::max(range_min, p.scan_min_range), rmax = std::min(range_max, p.scan_max_range);
  for (size_t i = 0; i < n; ++i) {
    const double r = ranges[i];
    valid[i] = std::isfinite(r) && r > rmin && r < rmax;
    const double a = angle_min + static_cast<double>(i) * angle_increment + static_cast<double>(i) * rotation_per_beam;
    x[i] = r * std::cos(a);
    y[i] = r * std::sin(a);
  }
  std::vector<double> ang, c4, s4;
  ang.reserve(n); c4.reserve(n); s4.reserve(n);
  for (size_t i = 0; i + 4 < n; ++i) {
    if (!valid[i] || !valid[i + 4] || !valid[i + 2]) {continue;}
    const double dx = x[i + 4] - x[i], dy = y[i + 4] - y[i];
    const double len = std::hypot(dx, dy);
    if (!(len > p.segment_min && len < p.segment_max)) {continue;}
    const double a = std::atan2(dy, dx);
    ang.push_back(a);
    c4.push_back(std::cos(4 * a));
    s4.push_back(std::sin(4 * a));
  }
  if (ang.size() < 20) {return out;}
  double sc = 0, ss = 0;
  for (size_t k = 0; k < ang.size(); ++k) {sc += c4[k]; ss += s4[k];}
  double wall = std::atan2(ss, sc) / 4;
  double rc = 0, rs = 0;
  size_t on = 0;
  for (size_t k = 0; k < ang.size(); ++k) {
    if (std::fabs(wrap_mod(4 * (ang[k] - wall))) / 4 < p.wall_tolerance) {rc += c4[k]; rs += s4[k]; ++on;}
  }
  if (on < 15) {return out;}
  out.ok = true;
  out.angle = std::atan2(rs, rc) / 4;
  out.quality = std::hypot(sc, ss) / static_cast<double>(ang.size());
  return out;
}

// wall direction -> robot yaw: of the four candidates (-wall + k * 90 deg) the one nearest yaw_guess
inline double lidar_yaw(double wall, double yaw_guess)
{
  const double cand = -wall;
  const int saved = std::fegetround();
  std::fesetround(FE_TONEAREST);                 // Python round(): halves to even
  const double k = std::nearbyint((yaw_guess - cand) / (kPi / 2));
  std::fesetround(saved);
  return wrap_mod(cand + k * kPi / 2);
}

// ---- yaw_compensation ------------------------------------------------------------------------------------------
class YawComp
{
public:
  enum class Ref {kLidar, kAmcl};
  YawComp(ImuOdom & core, Ref ref, double gain = 0.1, double max_jump = deg2rad(5.0), double min_quality = 0.35,
    double max_rate = 0.15, double deskew = -1.0)
  : core_(core), ref_(ref), gain_(gain), max_jump_(max_jump), min_quality_(min_quality), max_rate_(max_rate),
    deskew_(deskew) {}

  template<class Ranges>
  void scan(double t, const Ranges & ranges, double angle_min, double angle_increment, double range_min,
    double range_max, double time_increment)
  {
    if (ref_ != Ref::kLidar || !core_.ready()) {return;}
    if (std::fabs(core_.wz()) > max_rate_) {   // turning fast: the wall fit is off by degrees
      ++n_quality;
      return;
    }
    const double psi_g = core_.psi_at(t);
    const Wall w = wall_angle(ranges, angle_min, angle_increment, range_min, range_max,
        deskew_ * core_.wz() * time_increment);
    if (!w.ok || w.quality < min_quality_) {
      ++n_quality;
      return;
    }
    update(lidar_yaw(w.angle, psi_g + delta_.value_or(0.0)), psi_g);
  }

  void amcl(double t, double yaw)
  {
    if (ref_ != Ref::kAmcl || !core_.ready()) {return;}
    update(yaw, core_.psi_at(t));
  }

  std::optional<double> delta() const {return delta_;}
  int n_used = 0, n_jump = 0, n_quality = 0;

private:
  void update(double psi_ref, double psi_g)
  {
    const double fresh = wrap(psi_ref - psi_g);
    if (!delta_) {
      delta_ = fresh;
    } else {
      const double change = wrap(fresh - *delta_);
      if (std::fabs(change) > max_jump_) {
        ++n_jump;
        return;
      }
      delta_ = wrap(*delta_ + gain_ * change);
    }
    ++n_used;
    core_.yaw_offset = *delta_;
  }

  ImuOdom & core_;
  Ref ref_;
  double gain_, max_jump_, min_quality_, max_rate_, deskew_;
  std::optional<double> delta_;
};

// ---- scan throttle -----------------------------------------------------------------------------------------------
class ScanThrottle
{
public:
  explicit ScanThrottle(double hz) : period_(1.0 / hz) {}
  // true when the scan stamped t is passed on
  bool pass(double t)
  {
    if (!due_) {due_ = t;}
    if (t >= *due_ - 0.03) {                     // half a scan period early is still "on time"
      *due_ += period_;
      if (*due_ < t) {due_ = t + period_;}       // fell behind (scan gap): restart the clock
      return true;
    }
    return false;
  }

private:
  double period_;
  std::optional<double> due_;
};

// ---- robot box for the self filter -------------------------------------------------------------------------------
struct SelfBox
{
  double x0, x1, y0, y1;   // box in the base frame, margin included
  double lx = 0, ly = 0, lyaw = 0;   // LiDAR pose in the base frame

  // sets every reading whose point lands inside the box to +inf; returns how many
  template<class Ranges>
  int apply(Ranges & ranges, double angle_min, double angle_increment) const
  {
    int removed = 0;
    for (size_t i = 0; i < ranges.size(); ++i) {
      const double r = ranges[i];
      if (!std::isfinite(r)) {continue;}
      const double a = angle_min + static_cast<double>(i) * angle_increment + lyaw;
      const double px = lx + r * std::cos(a), py = ly + r * std::sin(a);
      if (px > x0 && px < x1 && py > y0 && py < y1) {
        ranges[i] = std::numeric_limits<typename Ranges::value_type>::infinity();
        ++removed;
      }
    }
    return removed;
  }
};

// ---- FlipGuard ---------------------------------------------------------------------------------------------------
// AMCL must not jump far from where the robot can be (2026-12-12: in the pa10 room, symmetric under a half turn, AMCL
// ended at the mirror pose and the mission drove to the wrong bins). The pose AMCL last gave and was trusted, moved by
// the odometry since (imu_odom: wheel distance + gyro heading), predicts the next one. An AMCL pose more than max_xy
// or max_yaw off that prediction `confirm` times in a row is a jump: the guard gives the predicted pose to put AMCL
// back (/initialpose). Smaller corrections are taken and become the new reference. reset(): a pose set on purpose
// (start pose fit, RViz 2D Pose Estimate) starts a new reference.
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}

inline Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{-c * a.x - s * a.y, s * a.x - c * a.y, wrap(-a.yaw)};
}

class FlipGuard
{
public:
  FlipGuard(double max_xy = 0.25, double max_yaw = 25.0 * kPi / 180.0, int confirm = 2)
  : max_xy_(max_xy), max_yaw_(max_yaw), confirm_(confirm) {}

  // One AMCL pose (map frame) and the odometry pose at the same time. Returns the pose to put AMCL back to on a jump.
  std::optional<Pose2> step(const Pose2 & amcl, const Pose2 & odom)
  {
    if (!ref_map_) {
      take(amcl, odom);
      return std::nullopt;
    }
    const Pose2 pred = compose(*ref_map_, compose(inverse(*ref_odom_), odom));
    last_error_xy = std::hypot(amcl.x - pred.x, amcl.y - pred.y);
    last_error_yaw = std::fabs(wrap(amcl.yaw - pred.yaw));
    if (last_error_xy <= max_xy_ && last_error_yaw <= max_yaw_) {
      take(amcl, odom);
      return std::nullopt;
    }
    if (++bad_ < confirm_) {
      return std::nullopt;   // keep the old reference: one odd update is not a jump yet
    }
    take(pred, odom);        // AMCL comes back to the prediction
    ++jumps;
    return pred;
  }

  void reset()
  {
    ref_map_.reset();
    ref_odom_.reset();
    bad_ = 0;
  }

  double last_error_xy = 0.0;
  double last_error_yaw = 0.0;
  int jumps = 0;

private:
  void take(const Pose2 & map, const Pose2 & odom)
  {
    ref_map_ = map;
    ref_odom_ = odom;
    bad_ = 0;
  }

  double max_xy_, max_yaw_;
  int confirm_;
  int bad_ = 0;
  std::optional<Pose2> ref_map_, ref_odom_;
};

}  // namespace logicat_localization
