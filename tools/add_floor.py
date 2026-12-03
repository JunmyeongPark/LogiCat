#!/usr/bin/env python3
"""Add the floor in front of the robot to MoveIt's planning scene (OMPL and cuMotion both plan against it).

The box only covers the floor in front of the chassis (x 0.13..0.83 m in base_footprint): a full plane would touch the
wheels and the base and make every state "in collision". Run after move_group is up:

    python3 tools/add_floor.py            # add / replace
    python3 tools/add_floor.py --remove
"""
import argparse

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

X0, X1, HALF_W, THICK = 0.13, 0.83, 0.6, 0.02  # top face at z = 0 (floor)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--remove", action="store_true")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("logicat_add_floor")
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not cli.wait_for_service(timeout_sec=10.0):
        raise SystemExit("/apply_planning_scene not available: is move_group running?")
    obj = CollisionObject(id="floor", operation=CollisionObject.REMOVE if a.remove else CollisionObject.ADD)
    obj.header.frame_id = "base_footprint"
    if not a.remove:
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[X1 - X0, 2 * HALF_W, THICK])]
        p = Pose()
        p.position.x, p.position.z, p.orientation.w = (X0 + X1) / 2, -THICK / 2, 1.0
        obj.primitive_poses = [p]
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [obj]
    fut = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    ok = fut.result() is not None and fut.result().success
    print(("removed" if a.remove else f"added floor box x {X0}..{X1} m, y ±{HALF_W} m, top z 0 (base_footprint)")
          if ok else "failed")
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
