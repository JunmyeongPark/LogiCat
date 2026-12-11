#!/usr/bin/env python3
"""One pick on the mission stack, without planning_master: the robot test of /detect + /execute_pick.

  1. arm to the start (observation) pose with joint1 0, gripper closed (detection uses the closed-jaw mask)
  2. /detect (logicat_perception, classifier vlm) -> every detection printed
  3. the nearest whole can/bottle/carton (not partial), moved to base_link by tf
  4. /execute_pick (learning/smolvla/pick_server.py) with that object; feedback phases and the result printed

Needs bringup (ros2_control, camera, tf), detect_server, model_server and pick_server running.

    python3 tools/pick_once.py [--class can] [--dry-run]
"""
import argparse
import math
import sys

import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped for tf2 transform)
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, PoseStamped
from logicat_interfaces.action import Detect, ExecutePick
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

START = [0.0, -0.446, -1.072, 1.985]
ARM = ["joint1", "joint2", "joint3", "joint4"]
GRIP_CLOSED = -0.003
OBJECTS = ("can", "bottle", "carton")
POSTURE = {0: "unknown", 1: "standing", 2: "lying"}


def wait(node, future, timeout=None):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def follow(node, client, joints, positions, seconds):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joints
    goal.trajectory.points = [JointTrajectoryPoint(positions=positions,
                                                   time_from_start=Duration(seconds=seconds).to_msg())]
    gh = wait(node, client.send_goal_async(goal))
    return gh.accepted and wait(node, gh.get_result_async()).result.error_code == 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--class", dest="cls", choices=OBJECTS, help="only this class")
    ap.add_argument("--dry-run", action="store_true", help="detect and choose, no pick")
    ap.add_argument("--frames", type=int, default=5)
    args = ap.parse_args()

    rclpy.init()
    node = Node("pick_once")
    tf = Buffer()
    TransformListener(tf, node)
    arm = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
    grip = ActionClient(node, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
    detect = ActionClient(node, Detect, "/detect")
    pick = ActionClient(node, ExecutePick, "/execute_pick")
    for name, c in (("arm", arm), ("gripper", grip), ("/detect", detect), ("/execute_pick", pick)):
        if not c.wait_for_server(timeout_sec=10.0) and not (args.dry_run and c is pick):
            sys.exit(f"{name} action server not available")

    print("start pose, gripper closed", flush=True)
    if not (follow(node, grip, ["gripper_left_joint"], [GRIP_CLOSED], 1.0) and follow(node, arm, ARM, START, 3.0)):
        sys.exit("could not reach the start pose")

    print("detect ...", flush=True)
    gh = wait(node, detect.send_goal_async(Detect.Goal(detect_bins=False, frames=args.frames)))
    res = wait(node, gh.get_result_async()).result
    if res.fault.code:
        sys.exit(f"detect fault {res.fault.code}: {res.fault.detail}")
    frame = res.header.frame_id
    if not tf.can_transform("base_link", frame, Time(), timeout=Duration(seconds=3.0)):
        sys.exit(f"no tf {frame} -> base_link")
    best = None
    for i, d in enumerate(res.detections):
        p = tf.transform(PointStamped(header=res.header, point=d.position), "base_link", timeout=Duration(seconds=1.0))
        p.header.stamp = Time().to_msg()
        rng = math.hypot(p.point.x, p.point.y)
        ok = d.object_class in OBJECTS and not d.partial and (not args.cls or d.object_class == args.cls)
        print(f"  [{i}] {d.object_class:<8} {POSTURE.get(d.posture, d.posture):<8} conf {d.confidence:.2f} "
              f"partial {d.partial!s:<5} base ({p.point.x:+.3f}, {p.point.y:+.3f}, {p.point.z:+.3f}) "
              f"range {rng:.3f} m{'  <- candidate' if ok else ''}", flush=True)
        if ok and (best is None or rng < best[0]):
            best = (rng, d, p)
    if best is None:
        sys.exit("no whole object to pick")
    rng, d, p = best
    print(f"target: {POSTURE.get(d.posture)} {d.object_class} at range {rng:.3f} m", flush=True)
    if args.dry_run:
        return

    goal = ExecutePick.Goal()
    goal.object_class, goal.posture = d.object_class, d.posture
    goal.object_pose = PoseStamped()
    goal.object_pose.header.frame_id = "base_link"
    goal.object_pose.pose.position = p.point
    goal.object_pose.pose.orientation.w = 1.0
    goal.grasp_height = float(d.height) / 2

    def feedback(msg):
        print(f"  phase: {msg.feedback.phase}", flush=True)

    gh = wait(node, pick.send_goal_async(goal, feedback_callback=feedback))
    if not gh.accepted:
        sys.exit("execute_pick rejected")
    r = wait(node, gh.get_result_async()).result
    print(f"result: success {r.success}, fault {r.fault.code or '-'} {r.fault.detail}, "
          f"gripper {r.gripper_position:.4f} m", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
