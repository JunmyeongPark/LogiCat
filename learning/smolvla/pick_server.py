#!/usr/bin/env python3
"""/execute_pick action server (logicat_interfaces/action/ExecutePick): the VLA pick on the mission stack.

The arm is ros2_control's (arm_controller / gripper_controller); the policy runs in the model server
(learning/smolvla/model_server.py, /model/predict_chunk). Per goal, in the order and with the settings of
learning/smolvla/robot_run.py --detect (learning/smolvla/integ.sh, the 2026-12-10 trials):

  0. detection pose (start pose, joint1 0), gripper closed (-0.010: the jaw mask is the closed jaw), slow profile
     (10/40); /detect, then robot_run's target rules and second looks (pick_detect.py): the robot's own plates and
     LiDAR wall boxes out, a partial object only with >= 0.9 and a known pose, else joint1 to it and the camera down
     / wrist up / to the side, and a scan behind the jaw when nothing is in sight. Target: the goal's class (and pose
     first), or the nearest object of any class when the goal names none
  1. joint1 to the object and the gripper open in one move (joints 2-4 at the start pose)
  2. VLA at 10 Hz with the joint profile of the trials (--acc 20 --vel 150): joint1 held at the object and given to the policy as 0 (relative: the dataset's joint1 is within
     +-0.17 rad), chunks blended (ensemble), each step's goal sent as a short trajectory of 5 points 20 ms apart
     (the leader-follower recording streamed goals at 50 Hz); stop when the joints settle (approach_stop.py), when the
     commanded TCP stays still close to the object, or after max_steps
  3. TCP pushed straight forward to the object range when it stopped short (at most 8 cm)
  4. gripper goal current per class (can 90, bottle 90, carton 60), closed to -0.010; holding = above closed +
     empty_margin
  5. back to the start pose with joint1 at the object, still holding (the lift), slow profile

No terminal input: the target is the object planning_master chose (the nearest pickable one).

    ~/.venvs/smolvla/bin/python learning/smolvla/pick_server.py --ros-args -p image_topic:=/camera/color/image_raw/compressed
"""
import math
import sys
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import CompressedImage, JointState, LaserScan
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[1] / "logicat_executor"), str(HERE.parents[1] / "tools")]
from approach_stop import ApproachStop  # noqa: E402
from logicat_executor import arm_ik  # noqa: E402
from camera_pose import CameraPose, set_robot  # noqa: E402
from logicat_interfaces.action import Detect, ExecutePick  # noqa: E402
import pick_detect as PD  # noqa: E402
from logicat_interfaces.msg import FaultCode  # noqa: E402
from logicat_interfaces.srv import PredictChunk  # noqa: E402

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"
LIMITS = np.array([[-1.52, 1.52], [-1.79, 1.57], [-1.08, 1.5707], [-0.567, 2.042]])   # logicat_control arm_ik (team ∩ mine)
POSTURES = {1: "standing", 2: "lying"}
GRIP_CURRENT = {"can": 90, "bottle": 90, "carton": 90}   # raw DYNAMIXEL goal current (robot_run.GRIP_CURRENT; carton 60 -> 90: 12-11 windforce08, 60 slipped while lifting)


def dur(t):
    return Duration(seconds=float(t)).to_msg()


class MjpegReader:
    """Latest JPEG from an MJPEG HTTP stream (tools/wrist_cam_mjpeg.py on the Pi, as the dataset was recorded)."""

    def __init__(self, url):
        self.url, self.jpg, self.t = url, None, 0.0
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                s = urllib.request.urlopen(self.url, timeout=5)
                buf = b""
                while True:
                    buf += s.read(16384)
                    i = buf.find(b"\xff\xd8")
                    j = buf.find(b"\xff\xd9", i + 2)
                    if i >= 0 and j > i:
                        self.jpg, self.t = buf[i:j + 2], time.monotonic()
                        buf = buf[j + 2:]
            except Exception:   # noqa: BLE001  reconnect
                time.sleep(1.0)


class PickServer(Node):
    def __init__(self):
        super().__init__("pick_server")
        p = lambda n, v: self.declare_parameter(n, v).value   # noqa: E731
        self.image_topic = p("image_topic", "/camera/color/image_raw/compressed")
        self.image_url = p("image_url", "")          # MJPEG stream instead of the topic, e.g. http://<pi>:8080/stream
        self.start_pose = np.array(p("start_pose", [0.0, -0.446, -1.072, 1.985]), float)
        self.hz = p("hz", 10.0)
        self.interp = int(p("interp", 5))
        self.max_step = p("max_step", 0.12)
        self.max_steps = int(p("max_steps", 150))
        self.replan = int(p("replan", 10))
        self.ens_k = p("ens_k", 0.1)
        self.settle_window = int(p("settle_window", 8))
        self.settle_tcp = p("settle_tcp", 0.01)
        self.settle_near = p("settle_near", 0.03)
        self.push = p("push", True)
        self.grip_open = p("grip_open", 0.0215)
        self.grip_closed = p("grip_closed", -0.010)   # ros2_control lower limit (mission.yaml grip.closed), as robot_run
        self.empty_margin = p("empty_margin", 0.002)
        self.move_time = p("move_time", 2.5)          # s for the turn to the object / the way back
        # robot_run --detect: detection before the pick, its gripper, the slow profile for moves and the VLA's profile
        self.detect = p("detect", True)
        self.detect_frames = int(p("detect_frames", 5))
        self.detect_grip = p("detect_grip", -0.010)
        self.goto_profile = [int(v) for v in p("goto_profile", [10, 40])]   # leader_follower GOTO_ACC, GOTO_VEL
        self.vla_profile = [int(v) for v in p("vla_profile", [20, 150])]    # robot_run --acc --vel
        self.hardware_node = p("hardware_node", "/turtlebot3manipulationsystem")
        set_robot(p("robot", "mine"))
        self.cp = CameraPose()
        self.scan = None
        self.image_max_age = p("image_max_age", 1.0)
        group = ReentrantCallbackGroup()
        self.q, self.q_t = {}, 0.0
        self.jpg, self.jpg_t, self.jpg_stamp = None, 0.0, 0.0
        self.create_subscription(JointState, p("joint_states", "/joint_states"), self.on_joints, 50,
                                 callback_group=group)
        self.mjpeg = MjpegReader(self.image_url) if self.image_url else None
        if not self.mjpeg:
            self.create_subscription(CompressedImage, self.image_topic, self.on_image, qos_profile_sensor_data,
                                     callback_group=group)
        self.pub_arm = self.create_publisher(JointTrajectory, p("arm_trajectory_topic", "/arm_controller/joint_trajectory"), 10)
        self.arm_action = ActionClient(self, FollowJointTrajectory,
                                       p("arm_action", "/arm_controller/follow_joint_trajectory"), callback_group=group)
        self.grip_action = ActionClient(self, FollowJointTrajectory,
                                        p("gripper_action", "/gripper_controller/follow_joint_trajectory"),
                                        callback_group=group)
        self.detect_action = ActionClient(self, Detect, p("detect_action", "/detect"), callback_group=group)
        self.create_subscription(LaserScan, p("scan_topic", "/scan"), self.on_scan, qos_profile_sensor_data,
                                 callback_group=group)
        self.hw_params = self.create_client(SetParameters, f"{self.hardware_node}/set_parameters", callback_group=group)
        self.predict = self.create_client(PredictChunk, p("predict_service", "/model/predict_chunk"), callback_group=group)
        self.server = ActionServer(self, ExecutePick, p("action", "/execute_pick"), execute_callback=self.execute,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info(f"/execute_pick ready: image {self.image_url or self.image_topic}, {self.hz:.0f} Hz x "
                               f"{self.interp} pieces, joint1 held + relative")

    # ---- inputs -------------------------------------------------------------------------------------------------
    def on_joints(self, m):
        for n, v in zip(m.name, m.position):
            self.q[n] = v
        self.q_t = time.monotonic()

    def on_scan(self, m):
        self.scan = m

    def on_image(self, m):
        # /camera/relay can send a pair's color after a newer color-only frame (tools/wrist_cam_throttle.py
        # --color-gap): keep the newest. A stamp more than 1 s back is a restarted camera, taken as is.
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.jpg_stamp - 1.0 < st < self.jpg_stamp:
            return
        self.jpg, self.jpg_t, self.jpg_stamp = bytes(m.data), time.monotonic(), st

    def image(self):
        if self.mjpeg:
            return self.mjpeg.jpg, self.mjpeg.t
        return self.jpg, self.jpg_t

    def arm_q(self):
        return np.array([self.q[n] for n in ARM_JOINTS], float) if all(n in self.q for n in ARM_JOINTS) else None

    # ---- outputs ------------------------------------------------------------------------------------------------
    def wait_future(self, fut, timeout, gh=None):
        t_end = time.monotonic() + timeout if timeout > 0 else float("inf")
        while not fut.done():
            if time.monotonic() > t_end or (gh is not None and gh.is_cancel_requested):
                return None
            time.sleep(0.005)
        return fut.result()

    def follow(self, client, names, q, t, gh=None):
        """One FollowJointTrajectory goal to q in t s; True when it succeeded."""
        if not client.wait_for_server(timeout_sec=5.0):
            return False
        traj = JointTrajectory(joint_names=list(names),
                               points=[JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=dur(t))])
        h = self.wait_future(client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj)), 10.0, gh)
        if h is None or not h.accepted:
            return False
        r = self.wait_future(h.get_result_async(), t + 10.0, gh)
        return r is not None and r.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def set_hw(self, **values):
        """Driver parameters (joints_profile_acceleration / _velocity, gripper_goal_current), applied in its write()."""
        if not self.hw_params.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning(f"execute_pick: {self.hardware_node}/set_parameters not available: {values} not set")
            return False
        req = SetParameters.Request(parameters=[
            Parameter(name=k, value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(v)))
            for k, v in values.items()])
        r = self.wait_future(self.hw_params.call_async(req), 3.0)
        ok = r is not None and all(x.successful for x in r.results)
        if not ok:
            self.get_logger().warning(f"execute_pick: setting {values} failed")
        time.sleep(0.1)   # one driver cycle
        return ok

    def profile(self, acc_vel):
        return self.set_hw(joints_profile_acceleration=acc_vel[0], joints_profile_velocity=acc_vel[1])

    def wait_arrived(self, q4, tol=40 * 2 * math.pi / 4096, timeout=4.0):
        """robot_run.wait_ticks: until every arm joint is within tol (40 ticks) of q4. FollowJointTrajectory reports
        success while the motors, slowed by the profile (10/40), are still on the way (2026-12-11: the push read
        r 0.268 at "reached", 0.286 0.5 s later), so measuring or closing right after it is too early."""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            q = self.arm_q()
            if q is not None and np.abs(q - np.asarray(q4, float)).max() <= tol:
                return True
            time.sleep(0.02)
        return False

    def move(self, q4, grip=None, t=None, gh=None):
        """Arm to q4 and, at the same time, the gripper to grip (None = stays); True when both arrived."""
        t = self.move_time if t is None else t
        results = {}
        threads = [threading.Thread(target=lambda: results.__setitem__(
            "arm", self.follow(self.arm_action, ARM_JOINTS, q4, t, gh)))]
        if grip is not None:
            threads.append(threading.Thread(target=lambda: results.__setitem__(
                "grip", self.follow(self.grip_action, [GRIPPER_JOINT], [grip], 1.0, gh))))
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        return all(results.values()) and self.wait_arrived(q4, timeout=8.0)

    def detect_once(self, gh):
        """/detect at the current pose; (detections, their base_link xyz, the joints they were seen with) or None."""
        if not self.detect_action.wait_for_server(timeout_sec=5.0):
            return None
        q4 = self.arm_q()
        h = self.wait_future(self.detect_action.send_goal_async(Detect.Goal(detect_bins=False,
                                                                             frames=self.detect_frames)), 10.0, gh)
        if h is None or not h.accepted:
            return None
        r = self.wait_future(h.get_result_async(), 60.0, gh)
        if r is None:
            return None
        res = r.result
        if res.fault.code:
            self.get_logger().warning(f"execute_pick: detect fault {res.fault.code}: {res.fault.detail}")
            return [], [], q4
        bases = self.cp.to_base(list(q4), [[d.position.x, d.position.y, d.position.z] for d in res.detections]) \
            if res.detections else []
        for i, (d, b) in enumerate(zip(res.detections, bases)):
            self.get_logger().info(f"  [{i}] {d.object_class} {d.confidence:.2f} {POSTURES.get(d.posture, '?')}"
                                   f"{' partial' if d.partial else ''}  base ({b[0]:+.3f}, {b[1]:+.3f}) "
                                   f"bbox {list(d.bbox)}")
        return list(res.detections), [np.asarray(b, float) for b in bases], q4

    def find_target(self, gh, cls, pose):
        """robot_run.detect_target without the menu: detection pose, gripper closed, detect, second looks.
        Returns the target dict (pick_detect.TargetSearch) or a reason string."""
        det_pose = np.r_[0.0, self.start_pose[1:]]
        self.profile(self.goto_profile)
        if np.abs(self.arm_q() - det_pose).max() > 0.03:
            self.move(det_pose, t=self.move_time, gh=gh)
            time.sleep(0.5)
        self.follow(self.grip_action, [GRIPPER_JOINT], [self.detect_grip], 1.0, gh)
        self.get_logger().info(f"execute_pick: gripper closed for detection: {self.q.get(GRIPPER_JOINT, 0):.4f} m")
        search = PD.TargetSearch(det_pose, arm_ik.J1_X, cls, pose, log=lambda s: self.get_logger().info(s))
        while True:
            if gh.is_cancel_requested:
                return "canceled"
            time.sleep(0.5)   # a fresh, still frame
            got = self.detect_once(gh)
            if got is None:
                return "detect not available"
            kind, *rest = search.step(*got, self.scan)
            if kind == "target":
                t = rest[0]
                self.get_logger().info(f"execute_pick: >>> target [{t['index']}] {t['cls']} {t['prob']:.2f} "
                                       f"(detected {t['detected_pose']}), joint1 {t['yaw']:+.3f} rad, range "
                                       f"{t['range']:.3f} m")
                return t
            if kind == "look":
                (yaw, q234), why = rest
                q = np.clip(np.r_[yaw, q234], LIMITS[:, 0], LIMITS[:, 1])
                self.get_logger().info(f"execute_pick: {why}: joint1 {q[0]:+.3f}, joints 2-4 {np.round(q[1:], 2).tolist()}")
                self.move(q, t=self.move_time, gh=gh)
                continue
            self.get_logger().info(f"execute_pick: {rest[0]}: back to the detection pose")
            self.move(det_pose, t=self.move_time, gh=gh)
            return rest[0]

    def stream(self, q_from, q_to, period):
        """The step's goal as `interp` points over one period (replaces the running trajectory)."""
        n = max(1, self.interp)
        traj = JointTrajectory(joint_names=ARM_JOINTS)
        for j in range(1, n + 1):
            q = q_from + (q_to - q_from) * j / n
            traj.points.append(JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=dur(j * period / n)))
        self.pub_arm.publish(traj)

    def chunk_async(self, jpg, state, task):
        req = PredictChunk.Request(state=[float(v) for v in state], task=task)
        req.image.format = "jpeg"
        req.image.data = jpg
        return self.predict.call_async(req)

    @staticmethod
    def chunk_of(res):
        if res is None or res.error:
            raise RuntimeError(res.error if res else "no answer")
        return np.asarray(res.actions, float).reshape(res.horizon, res.dim)[:, :4]

    # ---- goal ---------------------------------------------------------------------------------------------------
    def execute(self, gh):
        g = gh.request
        res = ExecutePick.Result()
        res.fault = FaultCode(code="", detail="")
        fb = ExecutePick.Feedback()

        def fail(code, detail):
            res.success, res.fault = False, FaultCode(code=code, detail=detail)
            res.gripper_position = float(self.q.get(GRIPPER_JOINT, float("nan")))
            self.get_logger().warning(f"execute_pick: {code} {detail}")
            gh.abort() if not gh.is_cancel_requested else gh.canceled()
            return res

        def phase(name):
            fb.phase = name
            gh.publish_feedback(fb)

        frame = g.object_pose.header.frame_id
        if frame not in ("", "base_link"):
            return fail("F90", f"object_pose frame {frame}: base_link expected")
        if self.arm_q() is None:
            return fail("F90", "no /joint_states for the arm")
        if not self.predict.wait_for_service(timeout_sec=5.0):
            return fail("F90", "model server /model/predict_chunk not available")
        cls = g.object_class if g.object_class in PD.CLASSES else ""
        pose = POSTURES.get(g.posture, "")
        if self.detect:
            # robot_run --detect: detection pose, gripper closed, detect + second looks, then the target's joints
            phase("detect")
            t = self.find_target(gh, cls, pose)
            if isinstance(t, str):
                return fail("F90" if t in ("canceled", "detect not available") else "F20", f"detection: {t}")
            cls, pose, yaw, rng = t["cls"], t["pose"], float(t["yaw"]), float(t["range"])
        else:
            x, y = g.object_pose.pose.position.x, g.object_pose.pose.position.y
            yaw, rng = math.atan2(y, x - arm_ik.J1_X), math.hypot(x - arm_ik.J1_X, y)
            pose = pose or "standing"
        yaw = float(np.clip(yaw, *LIMITS[0]))
        task = g.task_text or f"pick up the {pose} {cls}"
        current = int(g.gripper_goal_current) if g.gripper_goal_current > 0 else GRIP_CURRENT.get(cls, 0)
        self.get_logger().info(f"execute_pick: {task!r}, joint1 {yaw:+.3f} rad, range {rng:.3f} m, grip current "
                               f"{current or 'default'}")

        # joint1 to the object and the gripper open in one move (robot_run: one goal, slow profile)
        phase("turn")
        start = np.r_[yaw, self.start_pose[1:]]
        self.profile(self.goto_profile)
        if not self.move(start, grip=self.grip_open, t=self.move_time, gh=gh):
            return fail("F90", "turn to the object / gripper open failed")
        time.sleep(0.5)

        phase("approach")
        self.profile(self.vla_profile)
        reason = self.run_policy(gh, yaw, rng, task)
        self.profile(self.goto_profile)
        if reason in ("canceled", "no_image", "model"):
            return fail("F90", f"approach stopped: {reason}")
        if self.push:
            phase("push")
            self.push_to_range(rng, gh)

        phase("close")
        if current:
            self.set_hw(gripper_goal_current=current)
        self.follow(self.grip_action, [GRIPPER_JOINT], [self.grip_closed], 1.0, gh)
        time.sleep(0.5)   # robot_run move_gripper: position read 1.5 s after the close command
        pos = float(self.q.get(GRIPPER_JOINT, float("nan")))
        holding = pos > self.grip_closed + self.empty_margin
        self.get_logger().info(f"execute_pick: grip ({current or 'default'} raw): gripper {pos:.4f} m -> "
                               f"{'HOLDING' if holding else 'EMPTY'}")
        phase("lift")
        self.move(start, t=self.move_time, gh=gh)   # robot_run return_to_start: waits for the arm
        res.gripper_position = float(self.q.get(GRIPPER_JOINT, pos))
        if not holding:
            return fail("F21", f"gripper closed on nothing ({pos:.4f} m) after {reason}")
        res.success = True
        self.get_logger().info(f"execute_pick: holding ({pos:.4f} m) after {reason}")
        gh.succeed()
        return res

    def run_policy(self, gh, yaw, rng, task):
        period = 1.0 / self.hz
        q = self.arm_q()
        off = np.array([yaw, 0.0, 0.0, 0.0])                # policy frame = robot - off (joint1 relative)
        jpg, t_img = self.image()
        if jpg is None or time.monotonic() - t_img > self.image_max_age:
            return "no_image"
        try:
            chunk = self.chunk_of(self.wait_future(self.chunk_async(jpg, q - off, task), 10.0, gh)) + off
        except RuntimeError as e:
            self.get_logger().warning(f"execute_pick: chunk: {e}")
            return "model"
        chunks, c0, step = [(0, chunk)], 0, 0
        goal4, pending = q.copy(), None
        stop = ApproachStop(q, max_steps=self.max_steps)
        tcp_recent, lat, rtt = [], [], []   # server inference ms, request -> answer s
        t_next = t_run = time.monotonic()
        reason = None
        while reason is None:
            now = time.monotonic()
            if now < t_next:
                time.sleep(t_next - now)
            t_next += period
            if gh.is_cancel_requested:
                return "canceled"
            q = self.arm_q()
            # the next chunk a few steps before the current one has run `replan` steps; used from the step it was
            # asked at (actions it would have taken meanwhile are skipped)
            if pending is None and step - c0 >= max(1, self.replan - 4):
                jpg, t_img = self.image()
                if jpg is not None and time.monotonic() - t_img <= self.image_max_age:
                    fut, t_ask, done = self.chunk_async(jpg, q - off, task), time.monotonic(), {}
                    fut.add_done_callback(lambda _f, d=done: d.setdefault("t", time.monotonic()))
                    pending = (fut, step, t_ask, done)
            if pending is not None and pending[0].done() and step - c0 >= self.replan:
                try:
                    chunk = self.chunk_of(pending[0].result()) + off
                    c0 = pending[1]
                    chunks.append((c0, chunk))
                    lat.append(float(pending[0].result().latency_ms))
                    rtt.append(pending[3].get("t", time.monotonic()) - pending[2])
                except RuntimeError as e:
                    self.get_logger().warning(f"execute_pick: chunk: {e}")
                pending = None
            chunks = [(s0, ch) for s0, ch in chunks if step - s0 < len(ch)]
            if not chunks:
                return "model"
            w = np.array([math.exp(-self.ens_k * (step - s0)) for s0, _ in chunks])
            act = (w[:, None] * np.stack([ch[step - s0] for s0, ch in chunks])).sum(0) / w.sum()
            act[0] = yaw                                     # joint1 held at the object
            target = np.clip(act, goal4 - self.max_step, goal4 + self.max_step)
            goal_prev, goal4 = goal4, np.clip(target, LIMITS[:, 0], LIMITS[:, 1])
            self.stream(goal_prev, goal4, period)
            step += 1
            reason = stop.update(goal4)
            if reason is None:
                tcp_recent = (tcp_recent + [arm_ik.fk(*goal4[1:4])[:2]])[-self.settle_window:]
                if (len(tcp_recent) == self.settle_window
                        and np.ptp(np.array(tcp_recent), axis=0).max() < self.settle_tcp
                        and rng - tcp_recent[-1][0] < self.settle_near):
                    reason = "settled"
        self.get_logger().info(f"execute_pick: stopped: {reason} after {stop.steps} steps in "
                               f"{time.monotonic() - t_run:.1f} s ({stop.steps / max(time.monotonic() - t_run, 1e-3):.1f} Hz), "
                               f"chunk latency median {np.median(lat) if lat else 0:.0f} ms (server), "
                               f"{1000 * np.median(rtt) if rtt else 0:.0f} ms (request -> answer)")
        return reason

    def push_to_range(self, target_r, gh, tol=0.015, max_push=0.08, step=0.02):
        """TCP straight forward (z and pitch kept) to the object range, 2 cm at a time, when it stopped short."""
        q = self.arm_q()
        r, z, pitch = arm_ik.fk(*q[1:4])
        short = target_r - r
        if short <= tol:
            self.get_logger().info(f"execute_pick: range ok: TCP {r:.3f} m, object {target_r:.3f} m")
            return
        goal_r, path = r + min(short, max_push), []
        rr = r
        while rr < goal_r - 1e-4:
            rr = min(goal_r, rr + step)
            q234, c = arm_ik.ik(rr, z, pitch)
            qq = np.r_[q[0], q234]
            if abs(c) > 1 or np.any(qq < LIMITS[:, 0]) or np.any(qq > LIMITS[:, 1]):
                break
            path.append(qq)
        if not path:
            self.get_logger().info(f"execute_pick: push skipped: TCP {r:.3f} m, object {target_r:.3f} m, out of reach")
            return
        for qq in path:
            if not self.follow(self.arm_action, ARM_JOINTS, qq, 0.4, gh):
                break
            self.wait_arrived(qq)
        self.get_logger().info(f"execute_pick: push: TCP {r:.3f} -> {arm_ik.fk(*self.arm_q()[1:4])[0]:.3f} m "
                               f"(object {target_r:.3f} m)")


def main():
    rclpy.init()
    node = PickServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
