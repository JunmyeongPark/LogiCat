// C++ port of yawcomp_localization_kit/tools/start_pose_fit.py (same steps, options, output and exit codes).
//
// Find where the robot stands by fitting the LiDAR scan to the map, and give that pose to AMCL (/initialpose):
//   1. near AMCL's current pose: refine x, y, yaw to the best fit,
//   2. if that fits badly (< --min-fit): search the map (free cells on a 5 cm lattice x 5 deg headings, only within
//      --near if given), refine the best ones and list the candidates.
// Publishes /initialpose only when the fit is good and one candidate clearly wins.
// Exit code: 0 pose published (or --dry-run done), 1 no fit / no data, 2 two candidates fit about equally.
//
//   start_pose_fit [--scan /scan_filtered] [--base base_footprint] [--min-fit 0.85] [--pick N] [--near X,Y[,R]]
//                  [--dry-run] [--wait 20]
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace
{
constexpr double NEAR_WALL = 0.05;     // m: a scan point this close to a wall counts as fitting
constexpr double LATTICE = 0.05;       // m: search spacing
constexpr double HEADING_STEP = 5.0;   // deg: search headings
constexpr int MAX_POINTS = 240;        // scan points used per scan (evenly subsampled)
constexpr double INF = std::numeric_limits<double>::infinity();

double quat_yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// 1-D squared distance transform (Felzenszwalb & Huttenlocher), f: 0 at targets, INF elsewhere.
void edt_1d(const double * f, double * d, int n, std::vector<int> & v, std::vector<double> & z)
{
  int k = -1;
  for (int q = 0; q < n; ++q) {
    if (f[q] == INF) {continue;}
    if (k < 0) {
      v[0] = q; z[0] = -INF; z[1] = INF; k = 0; continue;
    }
    double s;
    while (true) {
      s = ((f[q] + double(q) * q) - (f[v[k]] + double(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
      if (s <= z[k] && k > 0) {--k;} else {break;}
    }
    if (s <= z[k]) {  // k == 0 and the new parabola covers the old one everywhere
      v[0] = q; z[0] = -INF; z[1] = INF; continue;
    }
    ++k; v[k] = q; z[k] = s; z[k + 1] = INF;
  }
  if (k < 0) {
    std::fill(d, d + n, INF);
    return;
  }
  int j = 0;
  for (int q = 0; q < n; ++q) {
    while (z[j + 1] < q) {++j;}
    double dq = q - v[j];
    d[q] = dq * dq + f[v[j]];
  }
}

// Exact euclidean distance [m] from each cell to the nearest target cell (as scipy distance_transform_edt).
std::vector<double> distance_field(const std::vector<char> & target, int h, int w, double res)
{
  std::vector<double> g(size_t(h) * w);
  for (size_t i = 0; i < g.size(); ++i) {g[i] = target[i] ? 0.0 : INF;}
  int n = std::max(h, w);
  std::vector<double> f(n), d(n);
  std::vector<int> v(n);
  std::vector<double> z(n + 1);
  for (int x = 0; x < w; ++x) {       // columns
    for (int y = 0; y < h; ++y) {f[y] = g[size_t(y) * w + x];}
    edt_1d(f.data(), d.data(), h, v, z);
    for (int y = 0; y < h; ++y) {g[size_t(y) * w + x] = d[y];}
  }
  for (int y = 0; y < h; ++y) {       // rows
    edt_1d(&g[size_t(y) * w], d.data(), w, v, z);
    for (int x = 0; x < w; ++x) {g[size_t(y) * w + x] = std::sqrt(d[x]) * res;}
  }
  return g;
}

struct Pt {double x, y;};

class Scorer
{
public:
  Scorer(const nav_msgs::msg::OccupancyGrid & grid, const std::vector<sensor_msgs::msg::LaserScan::SharedPtr> & scans,
    double lx, double ly, double lyaw)
  {
    const auto & info = grid.info;
    ox_ = info.origin.position.x;
    oy_ = info.origin.position.y;
    res_ = info.resolution;
    gh_ = info.height;
    gw_ = info.width;
    free_.resize(grid.data.size());
    for (size_t i = 0; i < grid.data.size(); ++i) {free_[i] = grid.data[i] == 0;}
    int up = std::max(1, int(std::lround(res_ / 0.01)));   // distances on a 1 cm grid
    fine_ = res_ / up;
    fh_ = gh_ * up;
    fw_ = gw_ * up;
    std::vector<char> occ(size_t(fh_) * fw_), fre(size_t(fh_) * fw_);
    for (int r = 0; r < fh_; ++r) {
      for (int c = 0; c < fw_; ++c) {
        bool o = grid.data[size_t(r / up) * gw_ + c / up] > 50;
        occ[size_t(r) * fw_ + c] = o;
        fre[size_t(r) * fw_ + c] = !o;
      }
    }
    // distance to the wall surface: from free space to the nearest wall cell, and from inside a wall to the nearest
    // free cell (a scan point deep inside a thick wall or an unmapped block does not fit)
    auto to_free = distance_field(fre, fh_, fw_, fine_);
    auto to_occ = distance_field(occ, fh_, fw_, fine_);
    dist_.resize(occ.size());
    for (size_t i = 0; i < occ.size(); ++i) {dist_[i] = occ[i] ? to_free[i] : to_occ[i];}
    for (const auto & sc : scans) {
      std::vector<double> r, a;
      double rmin = std::max<double>(sc->range_min, 0.05);
      for (size_t i = 0; i < sc->ranges.size(); ++i) {
        double ri = sc->ranges[i];
        if (std::isfinite(ri) && ri > rmin && ri < sc->range_max) {
          r.push_back(ri);
          a.push_back(sc->angle_min + double(i) * sc->angle_increment + lyaw);
        }
      }
      std::vector<Pt> pts;
      size_t n = r.size();
      auto add = [&](size_t i) {pts.push_back({lx + r[i] * std::cos(a[i]), ly + r[i] * std::sin(a[i])});};
      if (n > size_t(MAX_POINTS)) {
        for (int j = 0; j < MAX_POINTS; ++j) {add(size_t(double(j) * (n - 1) / (MAX_POINTS - 1)));}
      } else {
        for (size_t i = 0; i < n; ++i) {add(i);}
      }
      pts_.push_back(std::move(pts));
    }
  }

  // distances of the scan points of the newest `scans` scans (0 = all) at one pose
  void distances(double x, double y, double yaw, std::vector<double> & out, size_t scans = 0) const
  {
    out.clear();
    double c = std::cos(yaw), s = std::sin(yaw);
    size_t first = scans ? pts_.size() - std::min(scans, pts_.size()) : 0;
    for (size_t k = first; k < pts_.size(); ++k) {
      for (const auto & p : pts_[k]) {
        double px = x + c * p.x - s * p.y, py = y + s * p.x + c * p.y;
        int ci = int((px - ox_) / fine_), ri = int((py - oy_) / fine_);   // truncation, as numpy astype(int)
        out.push_back(ci >= 0 && ci < fw_ && ri >= 0 && ri < fh_ ? dist_[size_t(ri) * fw_ + ci] : 1.0);
      }
    }
  }

  std::pair<double, double> fit(double x, double y, double yaw) const
  {
    distances(x, y, yaw, buf_);
    if (buf_.empty()) {return {0.0, INF};}
    size_t near = 0;
    for (double d : buf_) {near += d < NEAR_WALL;}
    std::vector<double> m = buf_;
    size_t h = m.size() / 2;
    std::nth_element(m.begin(), m.begin() + h, m.end());
    double med = m[h];
    if (m.size() % 2 == 0) {
      double lo = *std::max_element(m.begin(), m.begin() + h);
      med = 0.5 * (med + lo);
    }
    return {double(near) / buf_.size(), med};
  }

  // 1 on the wall, 0 from NEAR_WALL on: peaks at the exact pose (the plain fit is flat within 5 cm)
  double soft(double x, double y, double yaw) const
  {
    distances(x, y, yaw, buf_);
    if (buf_.empty()) {return 0.0;}
    double s = 0.0;
    for (double d : buf_) {s += std::clamp(1.0 - d / NEAR_WALL, 0.0, 1.0);}
    return s / buf_.size();
  }

  std::tuple<double, double, double> refine(double x, double y, double yaw, int rounds = 8) const
  {
    static const std::pair<double, double> steps[] = {{0.04, 3.0}, {0.02, 1.0}, {0.01, 0.5}, {0.005, 0.25}};
    for (auto [step, ast_deg] : steps) {
      double ast = ast_deg * M_PI / 180.0;
      for (int i = 0; i < rounds; ++i) {
        double bs = soft(x, y, yaw), bx = x, by = y, ba = yaw;
        for (double dx : {-step, 0.0, step}) {
          for (double dy : {-step, 0.0, step}) {
            for (double da : {-ast, 0.0, ast}) {
              double s = soft(x + dx, y + dy, yaw + da);
              if (s > bs) {bs = s; bx = x + dx; by = y + dy; ba = yaw + da;}
            }
          }
        }
        if (bx == x && by == y && ba == yaw) {break;}
        x = bx; y = by; yaw = ba;
      }
    }
    return {x, y, yaw};
  }

  struct Cand {double fit, median, x, y, a;};

  std::vector<Cand> search(const std::optional<std::tuple<double, double, double>> & near) const
  {
    std::map<std::pair<long, long>, size_t> seen;
    std::vector<Pt> cells;   // one cell per lattice square, in map order
    for (int r = 0; r < gh_; ++r) {
      for (int c = 0; c < gw_; ++c) {
        if (!free_[size_t(r) * gw_ + c]) {continue;}
        double fx = ox_ + (c + 0.5) * res_, fy = oy_ + (r + 0.5) * res_;
        if (near && std::hypot(fx - std::get<0>(*near), fy - std::get<1>(*near)) > std::get<2>(*near)) {continue;}
        auto key = std::make_pair(long(std::nearbyint(fx / LATTICE)), long(std::nearbyint(fy / LATTICE)));
        if (seen.emplace(key, cells.size()).second) {cells.push_back({fx, fy});}
      }
    }
    std::vector<double> heads;
    for (double h = -180.0; h < 180.0; h += HEADING_STEP) {heads.push_back(h * M_PI / 180.0);}
    std::vector<std::tuple<double, double, double, double>> coarse;
    for (const auto & p : cells) {
      double best = -1.0, ba = 0.0;
      for (double a : heads) {
        distances(p.x, p.y, a, buf_, 1);
        size_t near_n = 0;
        for (double d : buf_) {near_n += d < NEAR_WALL;}
        double s = buf_.empty() ? 0.0 : double(near_n) / buf_.size();
        if (s > best) {best = s; ba = a;}
      }
      coarse.emplace_back(best, p.x, p.y, ba);
    }
    std::sort(coarse.rbegin(), coarse.rend());
    std::vector<Cand> cands;
    for (size_t i = 0; i < std::min<size_t>(15, coarse.size()); ++i) {
      auto [x, y, a] = refine(std::get<1>(coarse[i]), std::get<2>(coarse[i]), std::get<3>(coarse[i]), 5);
      auto f = fit(x, y, a);
      bool distinct = std::all_of(cands.begin(), cands.end(), [&](const Cand & c) {
            return std::hypot(x - c.x, y - c.y) > 0.15 || std::fabs(std::remainder(a - c.a, 2 * M_PI)) > 0.3;
          });
      if (distinct) {cands.push_back({f.first, f.second, x, y, a});}
    }
    std::sort(cands.begin(), cands.end(), [](const Cand & l, const Cand & r) {
        return std::tie(l.fit, l.median, l.x, l.y, l.a) > std::tie(r.fit, r.median, r.x, r.y, r.a);
      });
    return cands;
  }

private:
  double ox_, oy_, res_, fine_;
  int gh_, gw_, fh_, fw_;
  std::vector<char> free_;
  std::vector<double> dist_;
  std::vector<std::vector<Pt>> pts_;
  mutable std::vector<double> buf_;
};

struct Pose {double x, y, yaw, stamp;};

double deg(double r) {return r * 180.0 / M_PI;}
}  // namespace

int main(int argc, char ** argv)
{
  std::string scan_topic = "/scan_filtered", base = "base_footprint";
  double min_fit = 0.85, wait = 20.0;
  std::optional<int> pick;
  std::optional<std::tuple<double, double, double>> near;
  bool dry_run = false;
  std::vector<char *> ros_argv{argv[0]};
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i], val;
    auto eq = a.find('=');
    auto take = [&](const std::string & name) {
        if (a.rfind(name, 0) != 0) {return false;}
        if (eq != std::string::npos && a.substr(0, eq) == name) {val = a.substr(eq + 1); return true;}
        if (a == name && i + 1 < argc) {val = argv[++i]; return true;}
        return false;
      };
    if (a == "--dry-run") {dry_run = true;} else if (take("--scan")) {scan_topic = val;} else if (take("--base")) {
      base = val;
    } else if (take("--min-fit")) {min_fit = std::stod(val);} else if (take("--pick")) {pick = std::stoi(val);} else if (
      take("--wait"))
    {
      wait = std::stod(val);
    } else if (take("--near")) {
      std::vector<double> v;
      size_t s = 0;
      while (s <= val.size()) {
        size_t e = val.find(',', s);
        v.push_back(std::stod(val.substr(s, e == std::string::npos ? std::string::npos : e - s)));
        if (e == std::string::npos) {break;}
        s = e + 1;
      }
      near = std::make_tuple(v.at(0), v.at(1), v.size() > 2 ? v[2] : 0.6);
    } else {
      ros_argv.push_back(argv[i]);
    }
  }
  rclcpp::init(int(ros_argv.size()), ros_argv.data());
  auto n = rclcpp::Node::make_shared("start_pose_fit");
  nav_msgs::msg::OccupancyGrid::SharedPtr grid;
  std::deque<sensor_msgs::msg::LaserScan::SharedPtr> scans;
  size_t n_scans = 0;
  auto latched = rclcpp::QoS(1).transient_local().reliable();
  auto sub_map = n->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", latched,
      [&](nav_msgs::msg::OccupancyGrid::SharedPtr m) {grid = m;});
  auto sub_scan = n->create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::LaserScan::SharedPtr m) {
        scans.push_back(m);
        ++n_scans;
        if (scans.size() > 5) {scans.pop_front();}
      });
  auto pub = n->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
  tf2_ros::Buffer tf(n->get_clock());
  tf2_ros::TransformListener tl(tf, *n, false);
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(n);
  auto spin_for = [&](double sec) {
      auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
        ex.spin_once(std::chrono::milliseconds(50));
      }
    };
  auto lookup = [&](const std::string & parent, const std::string & child) -> std::optional<Pose> {
      try {
        auto t = tf.lookupTransform(parent, child, tf2::TimePointZero);
        return Pose{t.transform.translation.x, t.transform.translation.y, quat_yaw(t.transform.rotation),
          t.header.stamp.sec + t.header.stamp.nanosec * 1e-9};
      } catch (const tf2::TransformException &) {
        return std::nullopt;
      }
    };
  auto finish = [&](int code) {rclcpp::shutdown(); return code;};

  std::optional<Pose> lidar;
  auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
    spin_for(0.2);
    if (!scans.empty() && !lidar) {lidar = lookup(base, scans.back()->header.frame_id);}
    if (grid && n_scans >= 5 && lidar) {break;}
  }
  if (!grid || n_scans < 5 || !lidar) {
    std::string missing;
    auto add = [&](bool ok, const std::string & w) {if (!ok) {missing += (missing.empty() ? "" : ", ") + w;}};
    add(bool(grid), "/map");
    add(n_scans >= 5, scan_topic);
    add(bool(lidar), "TF " + base + " -> scan frame");
    std::printf("not ready: no %s (is the localization running?)\n", missing.c_str());
    return finish(1);
  }
  Scorer sc(*grid, std::vector<sensor_msgs::msg::LaserScan::SharedPtr>(scans.begin(), scans.end()),
    lidar->x, lidar->y, lidar->yaw);

  std::optional<Pose> amcl;
  end = std::chrono::steady_clock::now() + std::chrono::seconds(3);  // map -> odom comes with AMCL's next update
  while (!amcl && std::chrono::steady_clock::now() < end) {
    spin_for(0.2);
    amcl = lookup("map", base);
  }
  if (amcl && near && std::hypot(amcl->x - std::get<0>(*near), amcl->y - std::get<1>(*near)) > std::get<2>(*near)) {
    std::printf("AMCL pose (%.2f, %.2f) is not near (%.2f, %.2f): ignored\n", amcl->x, amcl->y,
      std::get<0>(*near), std::get<1>(*near));
    amcl.reset();
  }
  double bx = 0, by = 0, ba = 0;
  std::pair<double, double> f{0.0, INF};
  if (amcl) {
    auto f0 = sc.fit(amcl->x, amcl->y, amcl->yaw);
    std::tie(bx, by, ba) = sc.refine(amcl->x, amcl->y, amcl->yaw);
    f = sc.fit(bx, by, ba);
    std::printf("AMCL    x %.3f y %.3f yaw %6.1f : fit %3.0f %%\n", amcl->x, amcl->y, deg(amcl->yaw), f0.first * 100);
    std::printf("scanfit x %.3f y %.3f yaw %6.1f : fit %3.0f %%, median %.1f cm\n", bx, by, deg(ba),
      f.first * 100, f.second * 100);
  } else {
    std::printf("AMCL has no pose yet\n");
  }
  bool ambiguous = false;
  if (f.first < min_fit) {
    if (near) {
      std::printf("searching the whole map within %.2f m of (%.2f, %.2f) ...\n", std::get<2>(*near),
        std::get<0>(*near), std::get<1>(*near));
    } else {
      std::printf("searching the whole map ...\n");
    }
    std::fflush(stdout);
    auto cands = sc.search(near);
    for (size_t j = 0; j < std::min<size_t>(4, cands.size()); ++j) {
      const auto & c = cands[j];
      std::printf("  [%zu] x %.3f y %.3f yaw %6.1f : fit %3.0f %%, median %.1f cm\n", j, c.x, c.y, deg(c.a),
        c.fit * 100, c.median * 100);
    }
    if (cands.empty()) {
      std::printf("no candidate\n");
      return finish(1);
    }
    Scorer::Cand c = cands[0];
    if (pick) {
      if (*pick < 0 || *pick >= int(std::min<size_t>(4, cands.size()))) {
        std::printf("--pick=%d is not in the list\n", *pick);
        return finish(1);
      }
      c = cands[*pick];
    } else if (cands.size() > 1 && cands[0].fit - cands[1].fit < 0.05) {
      std::printf("two poses fit about equally (symmetric room): run again with --pick=N for the one where the "
        "robot really stands (check in RViz), or --near=X,Y\n");
      ambiguous = true;
    }
    f = {c.fit, c.median};
    bx = c.x; by = c.y; ba = c.a;
  }
  if (ambiguous) {return finish(2);}
  if (f.first < min_fit) {
    std::printf("best fit %.0f %% is below %.0f %%: nothing published. Set the pose in RViz (2D Pose Estimate) or "
      "give --near=X,Y\n", f.first * 100, min_fit * 100);
    return finish(1);
  }
  if (dry_run) {
    std::printf("dry run: would publish x %.3f y %.3f yaw %.1f\n", bx, by, deg(ba));
    return finish(0);
  }
  geometry_msgs::msg::PoseWithCovarianceStamped p;
  p.header.frame_id = "map";
  p.header.stamp = n->get_clock()->now();
  if (auto odom = lookup("odom", base)) {   // newest odom time: a 'now' stamp can be rejected as in the future
    p.header.stamp.sec = int(odom->stamp);
    p.header.stamp.nanosec = unsigned((odom->stamp - std::floor(odom->stamp)) * 1e9);
  }
  p.pose.pose.position.x = bx;
  p.pose.pose.position.y = by;
  p.pose.pose.orientation.z = std::sin(ba / 2);
  p.pose.pose.orientation.w = std::cos(ba / 2);
  p.pose.covariance[0] = p.pose.covariance[7] = 0.02 * 0.02;
  p.pose.covariance[35] = std::pow(2.0 * M_PI / 180.0, 2);
  for (int i = 0; i < 3; ++i) {
    pub->publish(p);
    spin_for(0.2);
  }
  spin_for(2.0);
  auto now = lookup("map", base);
  if (now) {
    std::printf("published /initialpose x %.3f y %.3f yaw %.1f; AMCL now x %.3f y %.3f yaw %.1f\n", bx, by, deg(ba),
      now->x, now->y, deg(now->yaw));
  } else {
    std::printf("published /initialpose x %.3f y %.3f yaw %.1f; AMCL has not answered yet, check RViz\n", bx, by,
      deg(ba));
  }
  return finish(0);
}
