// Self- and floor-collision check of arm joint configurations with libcumotion's RobotWorldInspector,
// exposed as a C ABI for Python ctypes (cumotion_check.py). Same sphere model as the cuMotion planner
// (isaac_ros/prepare_planner.py), same floor box as tools/add_floor.py. Build: ./build.sh
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <algorithm>

#include "Eigen/Core"
#include "cumotion/obstacle.h"
#include "cumotion/pose3.h"
#include "cumotion/robot_description.h"
#include "cumotion/robot_world_inspector.h"
#include "cumotion/world.h"

namespace {
struct Checker {
  std::unique_ptr<cumotion::RobotDescription> robot;
  std::shared_ptr<cumotion::World> world;
  cumotion::WorldViewHandle view;
  std::unique_ptr<cumotion::RobotWorldInspector> inspector;
  std::string names;
  cumotion::World::ObstacleHandle floor;
  std::vector<int> arm;  // world-collision spheres on moving links; the chassis would dominate the floor distance
};
}  // namespace

extern "C" {

// Floor: box with top face at z = 0 of the robot base frame, x in [x0, x1], y in [-half_w, half_w].
void *cc_create(const char *xrdf, const char *urdf, double x0, double x1, double half_w, double thick) {
  auto c = new Checker;
  c->robot = cumotion::LoadRobotFromFile(xrdf, urdf);
  c->world = cumotion::CreateWorld();
  auto floor = cumotion::CreateObstacle(cumotion::Obstacle::Type::CUBOID);
  floor->setAttribute(cumotion::Obstacle::Attribute::SIDE_LENGTHS, Eigen::Vector3d(x1 - x0, 2 * half_w, thick));
  c->floor = c->world->addObstacle(*floor, cumotion::Pose3::FromTranslation(Eigen::Vector3d((x0 + x1) / 2, 0, -thick / 2)));
  c->view = c->world->addWorldView();
  c->inspector = cumotion::CreateRobotWorldInspector(*c->robot, c->view);
  const std::set<std::string> moving = {"link2", "link3", "link4", "link5", "wrist_bracket", "camera_link",
                                         "gripper_left_link", "gripper_right_link"};
  for (int i = 0; i < c->inspector->numWorldCollisionSpheres(); ++i)
    if (moving.count(c->inspector->worldCollisionSphereFrameName(i))) c->arm.push_back(i);
  for (int i = 0; i < c->robot->numCSpaceCoords(); ++i) c->names += (i ? "," : "") + c->robot->cSpaceCoordName(i);
  return c;
}

const char *cc_joint_names(void *h) { return static_cast<Checker *>(h)->names.c_str(); }

// q: n x dof row-major. Per point: self collision (0/1), floor collision (0/1),
// min signed distance from the arm spheres (link2 onward) to the floor box (m).
void cc_check(void *h, const double *q, int n, int *self_hit, int *world_hit, double *dist) {
  auto c = static_cast<Checker *>(h);
  const int dof = c->robot->numCSpaceCoords();
  for (int i = 0; i < n; ++i) {
    Eigen::VectorXd x = Eigen::Map<const Eigen::VectorXd>(q + i * dof, dof);
    self_hit[i] = c->inspector->inSelfCollision(x);
    world_hit[i] = c->inspector->inCollisionWithObstacle(x);
    double d = 1e9;
    for (int k : c->arm) d = std::min(d, c->inspector->distanceToObstacle(c->floor, k, x));
    dist[i] = d;
  }
}

int cc_num_spheres(void *h) { return static_cast<Checker *>(h)->inspector->numWorldCollisionSpheres(); }

const char *cc_sphere_frame(void *h, int i) {
  static thread_local std::string name;
  name = static_cast<Checker *>(h)->inspector->worldCollisionSphereFrameName(i);
  return name.c_str();
}

// Sphere centers (base frame, n x 3) and radii for one configuration q (dof), for visualization.
void cc_spheres(void *h, const double *q, double *xyz, double *radius) {
  auto c = static_cast<Checker *>(h);
  Eigen::VectorXd x = Eigen::Map<const Eigen::VectorXd>(q, c->robot->numCSpaceCoords());
  std::vector<Eigen::Vector3d> pos;
  std::vector<double> rad;
  c->inspector->worldCollisionSpherePositions(x, pos);
  c->inspector->worldCollisionSphereRadii(rad);
  for (size_t i = 0; i < pos.size(); ++i) {
    for (int k = 0; k < 3; ++k) xyz[3 * i + k] = pos[i][k];
    radius[i] = rad[i];
  }
}

void cc_destroy(void *h) { delete static_cast<Checker *>(h); }
}
