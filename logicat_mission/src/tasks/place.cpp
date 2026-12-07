#include "logicat_mission/tasks/place.hpp"

#include <cmath>

namespace logicat_mission
{

Place::Place(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets)
: node_(node), sink_(std::move(sink)), robot_(robot), arm_(arm), targets_(targets),
  exec_(node, node.declare_parameter("place.action", std::string("/execute_place")))
{
  exec_timeout_ = node_.declare_parameter("place.executor_timeout", exec_timeout_);
  floor_x_ = node_.has_parameter("place.floor_x") ? node_.get_parameter("place.floor_x").as_double() :
    node_.declare_parameter("place.floor_x", floor_x_);
}

void Place::start_drop(uint64_t request_id, int32_t object_id)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  object_id_ = object_id;
  const auto o = targets_.object(object_id);
  if (!o) {
    error("unknown held object");
    return;
  }
  if (!robot_.gripper_holds()) {
    report(CheckStage::Execute, CheckReason::None, false,
      make_fault(FaultCode::F22_DROPPED, "gripper empty before the put-down"), "");
    return;
  }
  ExecutePlace::Goal g;
  g.object_class = o->object_class;
  g.bin_class = "floor";
  g.place_pose.header.frame_id = robot_.base_frame();
  g.place_pose.header.stamp = node_.now();
  g.place_pose.pose.position.x = floor_x_;
  g.place_pose.pose.orientation = quaternion_from_yaw(0.0);
  g.task_text = "put the " + o->object_class + " down on the floor";
  g.timeout = static_cast<float>(exec_timeout_);
  RCLCPP_INFO(node_.get_logger(), "put %s down on the floor %.2f m ahead", o->object_class.c_str(), floor_x_);
  const uint64_t id = request_id_;
  exec_.send(
    g,
    [this, id](const ActionCall<ExecutePlace>::Result & r) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!r.result) {
        error("execute_place returned no result");
        return;
      }
      if (!r.result->success) {
        report(CheckStage::Execute, CheckReason::None, false, r.result->fault, "");
        return;
      }
      arm_.move(arm_.drive_pose(), [this, id](bool ok, const std::string & why) {
          if (id != request_id_ || !running_) {
            return;
          }
          ok ? report(CheckStage::Execute, CheckReason::None, true, FaultCode(), "") :
          error("arm to drive pose: " + why);
        });
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        error(why);
      }
    });
}

void Place::start(uint64_t request_id, int32_t object_id, int32_t bin_index)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  object_id_ = object_id;

  const auto o = targets_.object(object_id);
  const auto b = targets_.bin(bin_index);
  const auto robot = robot_.pose();
  if (!o || !b || !robot) {
    error(!o ? "unknown held object" : !b ? "unknown bin " + std::to_string(bin_index) : "no robot pose");
    return;
  }
  // Place check (docs 4.6): still holding, and the bin takes this class.
  if (!robot_.gripper_holds()) {
    report(CheckStage::Execute, CheckReason::None, false,
      make_fault(FaultCode::F22_DROPPED, "gripper empty at the bin"), "");
    return;
  }
  if (TargetPlanner::bin_class_for(o->object_class) != b->bin_class) {
    report(CheckStage::Check, CheckReason::ClassMismatch, false, FaultCode(),
      o->object_class + " does not go into the " + b->bin_class + " bin");
    return;
  }

  // Bin opening in base_link
  const double dx = b->pose.pose.position.x - robot->x;
  const double dy = b->pose.pose.position.y - robot->y;
  ExecutePlace::Goal g;
  g.object_class = o->object_class;
  g.bin_class = b->bin_class;
  g.place_pose.header.frame_id = robot_.base_frame();
  g.place_pose.header.stamp = node_.now();
  g.place_pose.pose.position.x = std::cos(robot->yaw) * dx + std::sin(robot->yaw) * dy;
  g.place_pose.pose.position.y = -std::sin(robot->yaw) * dx + std::cos(robot->yaw) * dy;
  g.place_pose.pose.orientation = quaternion_from_yaw(yaw_of(b->pose.pose.orientation) - robot->yaw);
  g.task_text = "put the " + o->object_class + " into the " + b->bin_class + " bin";
  g.timeout = static_cast<float>(exec_timeout_);
  RCLCPP_INFO(node_.get_logger(), "place %s into the %s bin at x %.3f, y %.3f m", o->object_class.c_str(),
    b->bin_class.c_str(), g.place_pose.pose.position.x, g.place_pose.pose.position.y);

  const uint64_t id = request_id_;
  exec_.send(
    g,
    [this, id](const ActionCall<ExecutePlace>::Result & r) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!r.result) {
        error("execute_place returned no result");
        return;
      }
      if (!r.result->success) {
        report(CheckStage::Execute, CheckReason::None, false, r.result->fault, "");
        return;
      }
      if (!r.result->fault.code.empty()) {  // D5: success wins
        RCLCPP_WARN(node_.get_logger(), "place succeeded with fault %s, ignored", r.result->fault.code.c_str());
      }
      arm_.move(arm_.drive_pose(), [this, id](bool ok, const std::string & why) {
          if (id != request_id_ || !running_) {
            return;
          }
          ok ? report(CheckStage::Execute, CheckReason::None, true, FaultCode(), "") :
          error("arm to drive pose: " + why);
        });
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        error(why);
      }
    });
}

void Place::cancel()
{
  if (running_) {
    arm_.cancel();
  }
  running_ = false;
  exec_.cancel();
}

void Place::report(
  CheckStage stage, CheckReason reason, bool success, const FaultCode & fault, const std::string & detail)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::PlaceResult;
  e.module = Module::Place;
  e.request_id = request_id_;
  e.object_id = object_id_;
  e.stage = stage;
  e.reason = reason;
  e.success = success;
  e.fault = fault;
  e.detail = detail;
  sink_(e);
}

void Place::error(const std::string & detail)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::Error;
  e.module = Module::Place;
  e.request_id = request_id_;
  e.object_id = object_id_;
  e.detail = detail;
  sink_(e);
}

}  // namespace logicat_mission
