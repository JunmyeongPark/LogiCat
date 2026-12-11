"""IK executor: /execute_pick and /execute_place servers (stand-in for the VLA policy, same actions).

Arm: arm_controller FollowJointTrajectory (joint1-4). Gripper: gripper_controller FollowJointTrajectory
(gripper_left_joint, position). Holding is checked from /joint_states (gripper position above closed + margin).
The mission moves the arm to its carry/drive pose afterwards; this node ends a pick at the lift pose and a place
above the release point.
"""
import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from logicat_interfaces.action import ExecutePick, ExecutePlace
from logicat_interfaces.msg import FaultCode
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from logicat_executor import arm_ik


class Abort(Exception):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code, self.detail = code, detail


class Canceled(Exception):
    pass


def duration(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class IkExecutor(Node):
    def __init__(self):
        super().__init__('ik_executor')
        p = self.declare_parameter
        self.arm_action = p('arm_action', '/arm_controller/follow_joint_trajectory').value
        self.gripper_action = p('gripper_action', '/gripper_controller/follow_joint_trajectory').value
        self.grip_open = float(p('grip_open', 0.019).value)          # m, within -0.010..0.0225
        self.grip_closed = float(p('grip_closed', -0.010).value)     # command when closing (driver minimum)
        self.empty_margin = float(p('empty_margin', 0.002).value)    # <= grip_closed + margin: nothing held
        self.default_timeout = float(p('default_timeout', 40.0).value)
        self.move_time = float(p('move_time', 2.0).value)            # joint-space move to the first waypoint [s]
        self.segment_time = float(p('segment_time', 1.2).value)      # one straight Cartesian segment [s]
        self.gripper_time = float(p('gripper_time', 1.0).value)
        self.settle = float(p('settle', 0.3).value)
        self.bin_release_z = float(p('bin_release_z', 0.25).value)   # TCP height over a bin opening [m], unverified
        self.floor_release_z = float(p('floor_release_z', 0.0).value)  # 0: last grasp height + floor_clearance
        self.floor_clearance = float(p('floor_clearance', 0.010).value)
        self.default_grasp_z = float(p('default_grasp_z', 0.09).value)
        self.last_grasp_z = None
        self.lock = threading.Lock()   # one goal at a time
        self.js = {}
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, p('joint_states', '/joint_states').value, self.on_js, 20,
                                 callback_group=cb)
        self.arm = ActionClient(self, FollowJointTrajectory, self.arm_action, callback_group=cb)
        self.gripper = ActionClient(self, FollowJointTrajectory, self.gripper_action, callback_group=cb)
        common = dict(goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        ActionServer(self, ExecutePick, p('pick_action', '/execute_pick').value, execute_callback=self.pick, **common)
        ActionServer(self, ExecutePlace, p('place_action', '/execute_place').value, execute_callback=self.place,
                     **common)
        self.get_logger().info('ik_executor ready')

    # --- helpers -------------------------------------------------------------------------------------------------
    def on_js(self, msg):
        for i, n in enumerate(msg.name):
            self.js[n] = (msg.position[i] if i < len(msg.position) else math.nan,
                          msg.effort[i] if i < len(msg.effort) else math.nan)

    def on_goal(self, _):
        return GoalResponse.REJECT if self.lock.locked() else GoalResponse.ACCEPT

    def arm_now(self):
        try:
            return np.array([self.js[j][0] for j in arm_ik.ARM_JOINTS])
        except KeyError:
            raise Abort(FaultCode.F90_MODULE_ERROR, 'no /joint_states for the arm')

    def grip_now(self):
        if arm_ik.GRIPPER_JOINT not in self.js:
            raise Abort(FaultCode.F90_MODULE_ERROR, 'no /joint_states for the gripper')
        return self.js[arm_ik.GRIPPER_JOINT]

    def wait(self, fut, gh, deadline, client_goal=None):
        while not fut.done():
            if gh.is_cancel_requested:
                if client_goal is not None:
                    client_goal.cancel_goal_async()
                raise Canceled()
            if time.monotonic() > deadline:
                if client_goal is not None:
                    client_goal.cancel_goal_async()
                raise Abort(FaultCode.F90_MODULE_ERROR, 'executor timeout')
            time.sleep(0.02)
        return fut.result()

    def run(self, client, names, points, dt, gh, deadline):
        """Send one trajectory (points: list of position lists, dt: seconds between points) and wait for it."""
        if not client.wait_for_server(timeout_sec=2.0):
            raise Abort(FaultCode.F90_MODULE_ERROR, f'{client._action_name} not available')
        traj = JointTrajectory(joint_names=list(names))
        for k, q in enumerate(points):
            traj.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                    time_from_start=duration(dt[k] if isinstance(dt, list)
                                                                             else dt * (k + 1))))
        goal = FollowJointTrajectory.Goal(trajectory=traj)
        handle = self.wait(client.send_goal_async(goal), gh, deadline)
        if not handle.accepted:
            raise Abort(FaultCode.F90_MODULE_ERROR, f'{client._action_name} rejected the goal')
        res = self.wait(handle.get_result_async(), gh, deadline, handle)
        if res.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise Abort(FaultCode.F90_MODULE_ERROR,
                        f'{client._action_name} error {res.result.error_code} {res.result.error_string}')

    def move_to(self, q, gh, deadline):
        self.run(self.arm, arm_ik.ARM_JOINTS, [q], self.move_time, gh, deadline)

    def follow(self, qs, gh, deadline):
        self.run(self.arm, arm_ik.ARM_JOINTS, qs, self.segment_time / len(qs), gh, deadline)

    def grip(self, pos, gh, deadline):
        pos = min(max(pos, arm_ik.GRIP_MIN), arm_ik.GRIP_MAX)
        self.run(self.gripper, [arm_ik.GRIPPER_JOINT], [[pos]], self.gripper_time, gh, deadline)
        time.sleep(self.settle)

    def holding(self):
        return self.grip_now()[0] > self.grip_closed + self.empty_margin

    def serve(self, gh, result_type, body, feedback_type):
        if not self.lock.acquire(blocking=False):
            gh.abort()
            return result_type(success=False, fault=FaultCode(code=FaultCode.F90_MODULE_ERROR, detail='busy'))
        timeout = gh.request.timeout if gh.request.timeout > 0 else self.default_timeout
        deadline = time.monotonic() + timeout
        res = result_type()

        def phase(name):
            gh.publish_feedback(feedback_type(phase=name))
        try:
            body(gh.request, res, phase, gh, deadline)
            gh.succeed()
        except Canceled:
            res.success = False
            gh.canceled()
        except Abort as e:
            self.get_logger().warning(f'{e.code}: {e.detail}')
            res.success = False
            res.fault = FaultCode(code=e.code, detail=e.detail)
            gh.abort()  # the mission reads the result of ABORTED goals too (action_call.hpp)
        finally:
            self.lock.release()
        return res

    # --- pick ----------------------------------------------------------------------------------------------------
    def pick(self, gh):
        return self.serve(gh, ExecutePick.Result, self.pick_body, ExecutePick.Feedback)

    def pick_body(self, g, res, phase, gh, deadline):
        x, y = g.object_pose.pose.position.x, g.object_pose.pose.position.y
        z = float(g.grasp_height) if g.grasp_height > 0 else self.default_grasp_z
        if g.object_pose.header.frame_id not in ('', 'base_link', 'base_footprint'):
            raise Abort(FaultCode.F20_CANNOT_GRASP, f'object_pose frame {g.object_pose.header.frame_id} not base_link')
        plan = arm_ik.plan_pick(x, y, z)
        if plan is None:
            raise Abort(FaultCode.F20_CANNOT_GRASP, f'out of reach: x {x:.3f} y {y:.3f} grasp z {z:.3f}')
        self.get_logger().info(f'pick {g.object_class} at x {x:.3f} y {y:.3f} z {z:.3f}, pitch {plan["pitch"]:.2f}')
        phase('approach')
        self.grip(self.grip_open, gh, deadline)
        self.move_to(plan['pre'], gh, deadline)
        self.follow(plan['down'], gh, deadline)
        phase('close')
        self.grip(self.grip_closed, gh, deadline)
        res.gripper_position, res.gripper_effort = (float(v) for v in self.grip_now())
        if not self.holding():
            self.follow(plan['up'], gh, deadline)
            raise Abort(FaultCode.F21_GRASP_MISSED, f'gripper closed on nothing ({res.gripper_position:.4f} m)')
        phase('lift')
        self.follow(plan['up'], gh, deadline)
        phase('verify')
        time.sleep(self.settle)
        res.gripper_position, res.gripper_effort = (float(v) for v in self.grip_now())
        if not self.holding():
            raise Abort(FaultCode.F21_GRASP_MISSED, f'lost while lifting ({res.gripper_position:.4f} m)')
        self.last_grasp_z = z
        res.success = True

    # --- place ---------------------------------------------------------------------------------------------------
    def place(self, gh):
        return self.serve(gh, ExecutePlace.Result, self.place_body, ExecutePlace.Feedback)

    def place_body(self, g, res, phase, gh, deadline):
        if not self.holding():
            raise Abort(FaultCode.F22_DROPPED, 'gripper empty before the place')
        x, y = g.place_pose.pose.position.x, g.place_pose.pose.position.y
        floor = g.bin_class == 'floor'
        if floor:
            z = self.floor_release_z if self.floor_release_z > 0 else \
                (self.last_grasp_z or self.default_grasp_z) + self.floor_clearance
        else:
            z = self.bin_release_z
        plan = arm_ik.plan_place(x, y, z)
        if plan is None:
            raise Abort(FaultCode.F30_CANNOT_PLACE, f'out of reach: x {x:.3f} y {y:.3f} z {z:.3f}')
        self.get_logger().info(f'place {g.object_class} -> {g.bin_class} at x {x:.3f} y {y:.3f} z {z:.3f}, '
                               f'pitch {plan["pitch"]:.2f}, short {plan["short"]:.2f}')
        phase('reach')
        self.move_to(plan['above'], gh, deadline)
        if not self.holding():
            raise Abort(FaultCode.F22_DROPPED, 'dropped before the release point')
        self.follow(plan['down'], gh, deadline)
        phase('release')
        self.grip(self.grip_open, gh, deadline)
        phase('retract')
        self.follow(plan['up'], gh, deadline)
        phase('verify')
        # No camera check here: F31 (fell outside the bin) is not detected by this executor.
        res.success = True


def main():
    rclpy.init()
    node = IkExecutor()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
