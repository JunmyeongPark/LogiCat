#!/usr/bin/env python3
"""One pick on the mission stack, without planning_master: /execute_pick with no target, so pick_server runs the
whole robot_run --detect sequence itself (detection pose, gripper closed, /detect, second looks, the nearest object
or the asked class, joint1 + gripper open, VLA, grip, back holding).

Needs bringup (ros2_control, camera, /scan), detect_server, model_server and pick_server running.

    python3 tools/pick_once.py [--class can] [--pose standing]
"""
import argparse
import sys

import rclpy
from logicat_interfaces.action import ExecutePick
from rclpy.action import ActionClient
from rclpy.node import Node

POSTURE = {"": 0, "standing": 1, "lying": 2}


def wait(node, future):
    rclpy.spin_until_future_complete(node, future)
    return future.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--class", dest="cls", default="", choices=["", "can", "bottle", "carton"],
                    help="only this class (default: the nearest object of any class)")
    ap.add_argument("--pose", default="", choices=list(POSTURE), help="this pose first")
    args = ap.parse_args()

    rclpy.init()
    node = Node("pick_once")
    pick = ActionClient(node, ExecutePick, "/execute_pick")
    if not pick.wait_for_server(timeout_sec=10.0):
        sys.exit("/execute_pick not available")
    goal = ExecutePick.Goal(object_class=args.cls, posture=POSTURE[args.pose])
    gh = wait(node, pick.send_goal_async(goal, feedback_callback=lambda m: print(f"  phase: {m.feedback.phase}",
                                                                                 flush=True)))
    if not gh.accepted:
        sys.exit("execute_pick rejected")
    r = wait(node, gh.get_result_async()).result
    print(f"result: success {r.success}, fault {r.fault.code or '-'} {r.fault.detail}, "
          f"gripper {r.gripper_position:.4f} m", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
