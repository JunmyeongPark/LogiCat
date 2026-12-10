// planning_master's A* (logicat_mission plan_astar on its ObstacleGrid) on a saved map, for the drive test (stage 6).
//   mission_astar_cli MAP.yaml SX SY SYAW_DEG GX GY GYAW_DEG [LEAD_M]  -> "x,y,yaw" lines on stdout
// Same grid / A* parameters as config/mission.yaml and the same straight-in lead as PathPlanner::start.
// shortcut: map layer only (no LiDAR / camera layers); fine for the empty arena, not with new obstacles.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "logicat_mission/planning/astar.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"

using namespace logicat_mission;

static nav_msgs::msg::OccupancyGrid load_map(const std::string & yaml)
{
  std::ifstream y(yaml);
  std::string line, image;
  double res = 0.05, ox = 0, oy = 0, occ = 0.65, fr = 0.196;
  int negate = 0;
  while (std::getline(y, line)) {
    auto v = line.substr(line.find(':') + 1);
    if (line.rfind("image:", 0) == 0) {std::istringstream(v) >> image;}
    if (line.rfind("resolution:", 0) == 0) {res = std::stod(v);}
    if (line.rfind("negate:", 0) == 0) {negate = std::stoi(v);}
    if (line.rfind("occupied_thresh:", 0) == 0) {occ = std::stod(v);}
    if (line.rfind("free_thresh:", 0) == 0) {fr = std::stod(v);}
    if (line.rfind("origin:", 0) == 0) {std::sscanf(v.c_str(), " [%lf, %lf", &ox, &oy);}
  }
  if (image[0] != '/') {image = yaml.substr(0, yaml.rfind('/') + 1) + image;}
  std::ifstream f(image, std::ios::binary);
  std::string magic;
  int w, h, maxv;
  f >> magic >> w >> h >> maxv;
  f.get();
  if (magic != "P5") {throw std::runtime_error("only binary P5 pgm");}
  std::vector<unsigned char> px(static_cast<size_t>(w) * h);
  f.read(reinterpret_cast<char *>(px.data()), px.size());
  nav_msgs::msg::OccupancyGrid m;
  m.header.frame_id = "map";
  m.info.resolution = res;
  m.info.width = w;
  m.info.height = h;
  m.info.origin.position.x = ox;
  m.info.origin.position.y = oy;
  m.info.origin.orientation.w = 1.0;
  m.data.resize(px.size());
  for (int r = 0; r < h; ++r) {  // pgm row 0 is the top, map row 0 the bottom (as map_server, trinary)
    for (int c = 0; c < w; ++c) {
      double p = px[static_cast<size_t>(r) * w + c] / 255.0;
      p = negate ? p : 1.0 - p;
      m.data[static_cast<size_t>(h - 1 - r) * w + c] = p > occ ? 100 : (p < fr ? 0 : -1);
    }
  }
  return m;
}

int main(int argc, char ** argv)
{
  if (argc < 8) {
    std::fprintf(stderr, "usage: %s MAP.yaml SX SY SYAW_DEG GX GY GYAW_DEG [LEAD_M]\n", argv[0]);
    return 2;
  }
  const double d2r = M_PI / 180.0;
  Pose2D start{std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]) * d2r};
  Pose2D goal{std::stod(argv[5]), std::stod(argv[6]), std::stod(argv[7]) * d2r};
  const double lead = argc > 8 ? std::stod(argv[8]) : 0.0;
  GridParams gp;  // mission.yaml grid: 0.03, 65, unknown free, 0.19 / 0.28
  gp.resolution = 0.03; gp.occupied_from = 65; gp.unknown_is_obstacle = false;
  gp.drive_padding = 0.19; gp.rotate_padding = 0.28;
  ObstacleGrid grid(gp);
  grid.set_map(load_map(argv[1]));
  grid.update();
  AStarParams ap;
  ap.start_escape = 0.15;
  const Pose2D pre{goal.x - lead * std::cos(goal.yaw), goal.y - lead * std::sin(goal.yaw), goal.yaw};
  auto r = plan_astar(grid, start, pre, ap);
  if (!r.found) {
    std::fprintf(stderr, "A* failed: error %u %s\n", r.error, r.detail.c_str());
    return 1;
  }
  auto poses = r.poses;
  if (lead > 0.0) {  // PathPlanner::start: straight in, one pose every 3 cm facing the goal
    const int n = std::max(1, static_cast<int>(std::ceil(lead / 0.03)));
    for (int i = 1; i <= n; ++i) {
      const double back = lead * (1.0 - static_cast<double>(i) / n);
      poses.push_back(Pose2D{goal.x - back * std::cos(goal.yaw), goal.y - back * std::sin(goal.yaw), goal.yaw});
    }
  }
  for (const auto & p : poses) {std::printf("%.4f,%.4f,%.5f\n", p.x, p.y, p.yaw);}
  std::fprintf(stderr, "A*: %zu poses, %.2f m\n", poses.size(), path_length(poses));
  return 0;
}
