"""control_master: the only ROS node of the control block (plan 6). The logic is in core.ControlCore.

Callbacks only store what arrives (latest value or queue); everything is computed in the 50 Hz tick:
  tick: TF map -> base_footprint + /joint_states -> RobotState, queued goals / /estop / trajectory results -> Inputs,
        ControlCore.tick() -> /cmd_vel_smoothed, /track/status, /arm/status, FollowJointTrajectory goals / cancels.
In:  /track/goal (TrackGoal), /arm/goal (ArmGoal), /estop (std_msgs/Empty), /joint_states, TF
Out: /cmd_vel_smoothed (TwistStamped -> collision_monitor -> /cmd_vel), /track/status, /arm/status (reliable,
     transient_local depth 1), /arm_controller/follow_joint_trajectory, /gripper_controller/follow_joint_trajectory
"""
import collections
import dataclasses
import math

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import PoseStamped
from logicat_interfaces.action import ExecutePick
from logicat_interfaces.msg import ArmGoal, ArmStatus, FaultCode, TrackGoal, TrackStatus
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from logicat_control.arm_controller import PICK, PLACE, ArmGoalData, TrajResult
from logicat_control.core import STATE_NAMES, ControlCore, Inputs, Params, TrackGoalData
from logicat_control.robot_state import Pose2D, RobotState


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotate(q, v):
    """Rotate vector v (x, y, z) by quaternion q."""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def duration(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class ControlMaster(Node):
    def __init__(self):
        super().__init__('control_master')
        self.params = Params()
        for section in ('core', 'lateral', 'longitudinal', 'goal', 'progress', 'arm', 'gripper'):
            self.declare_section(section, getattr(self.params, section))
        p = self.declare_parameter
        self.map_frame = p('frames.map', 'map').value
        self.base_frame = p('frames.base', 'base_footprint').value
        self.arm_frame = p('frames.arm_base', 'base_link').value
        self.action_wait = float(p('action_wait', 0.0).value)   # s to wait for a missing trajectory server -> F90, 0 = no limit
        self.params.core.map_frame = self.map_frame
        self.core = ControlCore(self.params)

        # stored by the callbacks, used by the tick
        self.track_goals = collections.deque()
        self.arm_goals = collections.deque()
        self.estop = False
        self.joints = {}
        self.action_events = collections.deque()   # (kind, request id, payload) from action client callbacks

        self.handles = {}          # request id -> accepted goal handle
        self.unsent = {}           # request id -> (request, first try time): server not ready yet
        self.cancel_on_accept = set()

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # plan 7: reliable, transient_local depth 1. Subscribers need depth > 1: a replaced goal's CANCELED and the new
        # goal's RUNNING go out in the same tick, a depth-1 reader keeps only the second
        latched = QoSProfile(depth=int(p('status_depth', 10).value), reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(TrackGoal, p('topics.track_goal', '/track/goal').value,
                                 self.on_track_goal, reliable)
        self.create_subscription(ArmGoal, p('topics.arm_goal', '/arm/goal').value, self.on_arm_goal, reliable)
        self.create_subscription(Empty, p('topics.estop', '/estop').value, self.on_estop, reliable)
        self.create_subscription(JointState, p('topics.joint_states', '/joint_states').value, self.on_joints, 20)
        self.pub_cmd = self.create_publisher(TwistStamped, p('topics.cmd_vel', '/cmd_vel_smoothed').value, 10)
        self.pub_track = self.create_publisher(TrackStatus, p('topics.track_status', '/track/status').value, latched)
        self.pub_arm = self.create_publisher(ArmStatus, p('topics.arm_status', '/arm/status').value, latched)
        self.traj_clients = {
            'arm': ActionClient(self, FollowJointTrajectory,
                                p('actions.arm', '/arm_controller/follow_joint_trajectory').value),
            'gripper': ActionClient(self, FollowJointTrajectory,
                                    p('actions.gripper', '/gripper_controller/follow_joint_trajectory').value),
            'execute_pick': ActionClient(self, ExecutePick, p('actions.execute_pick', '/execute_pick').value),
        }
        self.pick_ids = set()      # request ids sent to execute_pick (their results are ExecutePick results)
        self.create_timer(1.0 / self.params.core.rate, self.tick)
        lo, lat = self.params.longitudinal, self.params.lateral
        self.get_logger().info(
            f'control_master: PP {lat.mode} L_d {lat.ld:.2f}, NORMAL {lo.v_normal:.2f} / APPROACH {lo.v_approach:.2f} '
            f'/ REVERSE {lo.v_reverse:.2f} m/s, pose {self.map_frame} -> {self.base_frame}, '
            f'pick_method {self.params.arm.pick_method}')

    def declare_section(self, section, obj):
        """Declare every field of a module's params dataclass as `section.field` and read it back."""
        for f in dataclasses.fields(obj):
            default = getattr(obj, f.name)
            v = self.declare_parameter(f'{section}.{f.name}', default,
                                       ParameterDescriptor(dynamic_typing=True)).value
            if isinstance(default, bool):
                v = bool(v)
            elif isinstance(default, int):
                v = int(v)
            elif isinstance(default, float):
                v = float(v)
            elif isinstance(default, list):
                v = [float(x) for x in v]
            setattr(obj, f.name, v)

    # ---- callbacks: store only ----------------------------------------------------------------------------------
    def on_track_goal(self, msg):
        self.track_goals.append(msg)

    def on_arm_goal(self, msg):
        self.arm_goals.append(msg)

    def on_estop(self, _):
        self.estop = True

    def on_joints(self, msg):
        for i, n in enumerate(msg.name):
            if i < len(msg.position):
                self.joints[n] = msg.position[i]

    def on_goal_response(self, rid, fut):
        self.action_events.append(('response', rid, fut.result()))

    def on_result(self, rid, fut):
        self.action_events.append(('result', rid, fut.result()))

    # ---- tick ---------------------------------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        now = self.now()
        robot = RobotState(pose=self.pose(), joints=dict(self.joints))
        try:
            inputs = Inputs(track_goals=[self.track_goal(m) for m in self.drain(self.track_goals)],
                            arm_goals=[self.arm_goal(m) for m in self.drain(self.arm_goals)],
                            estop=self.estop, traj_results=self.action_step(now))
            self.estop = False
            self.publish(self.core.tick(now, robot, inputs))
        except Exception as e:  # noqa: BLE001 - never leave the robot driving on an unexpected error
            self.get_logger().error(f'control tick failed: {e!r} -> stop')
            self.publish(self.core.on_error(robot, f'control error: {e!r}'))

    @staticmethod
    def drain(q):
        items = []
        while q:
            items.append(q.popleft())
        return items

    def pose(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception:  # noqa: BLE001 - no TF (yet): the core waits
            return None
        t = tr.transform
        return Pose2D(t.translation.x, t.translation.y, quat_yaw(t.rotation), stamp_s(tr.header.stamp))

    def track_goal(self, m):
        frame = m.path.header.frame_id or (m.path.poses[0].header.frame_id if m.path.poses else '')
        path = [(q.pose.position.x, q.pose.position.y, quat_yaw(q.pose.orientation)) for q in m.path.poses]
        return TrackGoalData(id=m.id, mode=m.mode, path=path, frame=frame,
                             approach_distance=float(m.approach_distance), precise_end=bool(m.precise_end),
                             distance=float(m.distance), angle=float(m.angle))

    def arm_goal(self, m):
        g = ArmGoalData(id=m.id, mode=m.mode, pose_name=m.pose_name, joint1=float(m.joint1),
                        object_class=m.object_class, posture=m.posture, yaw=float(m.yaw),
                        grasp_height_ratio=float(m.grasp_height_ratio), object_height=float(m.object_height),
                        bin_class=m.bin_class, grip_open=bool(m.grip_open))
        if m.mode in (PICK, PLACE):
            g.target, g.target_detail = self.to_arm_frame(m.target)
        return g

    def to_arm_frame(self, ps):
        """PointStamped -> (x, y, z) in the arm base frame, or (None, why)."""
        p, frame = ps.point, ps.header.frame_id
        if frame in ('', self.arm_frame, self.base_frame):
            return (p.x, p.y, p.z), ''
        try:
            tr = self.tf_buffer.lookup_transform(self.arm_frame, frame, Time())
        except Exception as e:  # noqa: BLE001
            return None, f'target frame {frame}: no TF to {self.arm_frame} ({type(e).__name__})'
        t = tr.transform
        x, y, z = rotate(t.rotation, (p.x, p.y, p.z))
        return (x + t.translation.x, y + t.translation.y, z + t.translation.z), ''

    # ---- trajectory actions -------------------------------------------------------------------------------------
    def action_step(self, now):
        """Handle stored action events and retry unsent goals; returns TrajResult list for the core."""
        results = []
        for kind, rid, payload in self.drain(self.action_events):
            if kind == 'response':
                if not payload.accepted:
                    self.cancel_on_accept.discard(rid)
                    results.append(TrajResult(rid, False, 'trajectory goal rejected'))
                elif rid in self.cancel_on_accept:
                    self.cancel_on_accept.discard(rid)
                    payload.cancel_goal_async()
                else:
                    self.handles[rid] = payload
                    payload.get_result_async().add_done_callback(lambda f, rid=rid: self.on_result(rid, f))
            elif kind == 'result':
                self.handles.pop(rid, None)
                r = payload.result
                if rid in self.pick_ids:
                    self.pick_ids.discard(rid)
                    ok = payload.status == GoalStatus.STATUS_SUCCEEDED and r.success
                    results.append(TrajResult(rid, ok, '' if ok else (r.fault.detail or f'execute_pick status {payload.status}'),
                                              '' if ok else r.fault.code))
                    continue
                ok = payload.status == GoalStatus.STATUS_SUCCEEDED and \
                    r.error_code == FollowJointTrajectory.Result.SUCCESSFUL
                results.append(TrajResult(rid, ok, '' if ok else
                                          f'trajectory status {payload.status} error {r.error_code} {r.error_string}'))
        for rid, (req, t0) in list(self.unsent.items()):
            client = self.traj_clients[req.controller]
            if client.server_is_ready():
                del self.unsent[rid]
                self.send_traj(req)
            elif self.action_wait > 0.0 and now - t0 > self.action_wait:   # 0 = wait as long as it takes
                del self.unsent[rid]
                results.append(TrajResult(rid, False, f'{req.controller} trajectory server not available'))
        return results

    def send_traj(self, req):
        if req.controller == 'execute_pick':
            self.send_pick(req)
            return
        traj = JointTrajectory(joint_names=list(req.joint_names))
        for k, (q, t) in enumerate(zip(req.points, req.times)):
            pt = JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=duration(t))
            if req.velocities is not None and req.velocities and isinstance(req.velocities[0], (list, tuple)):
                pt.velocities = [float(v) for v in req.velocities[k]]   # one list per point
            elif req.velocities is not None and k == len(req.points) - 1:
                pt.velocities = [float(v) for v in req.velocities]
            traj.points.append(pt)
        fut = self.traj_clients[req.controller].send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        fut.add_done_callback(lambda f, rid=req.id: self.on_goal_response(rid, f))

    def send_pick(self, req):
        """ExecutePick goal for the VLA pick server; the object in the arm base frame, yaw = long axis."""
        k = req.pick
        g = ExecutePick.Goal(object_class=k['object_class'], posture=int(k['posture']),
                             grasp_height=float(k['grasp_z']))
        g.object_pose = PoseStamped()
        g.object_pose.header.frame_id = self.arm_frame
        g.object_pose.header.stamp = self.get_clock().now().to_msg()
        x, y, z = k['target']
        g.object_pose.pose.position.x, g.object_pose.pose.position.y, g.object_pose.pose.position.z = x, y, z
        yaw = float(k['yaw']) if not math.isnan(k['yaw']) else 0.0
        g.object_pose.pose.orientation.z, g.object_pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pick_ids.add(req.id)
        fut = self.traj_clients['execute_pick'].send_goal_async(g)
        fut.add_done_callback(lambda f, rid=req.id: self.on_goal_response(rid, f))

    # ---- outputs ------------------------------------------------------------------------------------------------
    def send_cmd(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.base_frame
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def log_end(self, text, failed):
        if failed:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def publish(self, out):
        if out.cmd is not None:
            self.send_cmd(*out.cmd)
        for s in out.track_status:
            self.pub_track.publish(TrackStatus(
                id=s.id, state=s.state, mode=s.mode, error_code=s.error_code, detail=s.detail,
                remaining=float(s.remaining), lateral_error=float(s.lateral_error), commanding=s.commanding))
            if s.state != TrackStatus.RUNNING:
                self.log_end(f'track goal {s.id}: {STATE_NAMES[s.state]} {s.error_code or ""} {s.detail}',
                             s.state == TrackStatus.FAILED)
        for s in out.arm_status:
            self.pub_arm.publish(ArmStatus(
                id=s.id, state=s.state, phase=s.phase, holding=s.holding, gripper_position=float(s.gripper_position),
                fault=FaultCode(code=s.fault_code, detail=s.fault_detail)))
            if s.state != ArmStatus.RUNNING:
                self.log_end(f'arm goal {s.id}: {STATE_NAMES[s.state]} {s.fault_code} {s.fault_detail}',
                             s.state == ArmStatus.FAILED)
        for rid in out.traj_cancels:
            if rid in self.handles:
                self.handles.pop(rid).cancel_goal_async()
            elif rid in self.unsent:
                del self.unsent[rid]
            else:
                self.cancel_on_accept.add(rid)     # goal sent, response not handled yet
        for req in out.traj_requests:
            self.unsent[req.id] = (req, self.now())
        self.action_step_send()

    def action_step_send(self):
        """Send new requests whose server is ready right away (the rest is retried in the next tick)."""
        for rid, (req, _) in list(self.unsent.items()):
            if self.traj_clients[req.controller].server_is_ready():
                del self.unsent[rid]
                self.send_traj(req)


def main():
    rclpy.init()
    node = ControlMaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            for _ in range(5):                   # make sure the robot stops
                node.send_cmd(0.0, 0.0)
        except Exception:  # noqa: BLE001 - shutting down
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
