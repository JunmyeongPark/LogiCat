#!/usr/bin/env python3
"""Integration check of the hardware state machine (rows H1-H7, docs/state-machine-design.md 9.3) against
`robot.launch.py mode:=mock` and `mission.launch.py mock:=true`, which must already run on this ROS domain.
Publishes a fake map -> odom itself. Nothing moves: mock hardware only.

    python3 hardware_mock_check.py
    python3 hardware_mock_check.py --hardware-only   # against mission.launch.py hardware_only:=true

--hardware-only is for the real robot (wheels lifted, no Cartographer, no Nav2): no planning_master runs, so
the W3/G1 mission steps are skipped. Instead it checks H3 (RUN -> stop -> IDLE) and H5 (a fake unrecoverable
/mission/state in RUN). Nothing is commanded to move; FAULT deactivates diff_drive_controller (wheels halt)
and the H4c step switches joint_state_broadcaster off and on.
Prints one line per step and exits 1 if any step fails.
"""
import argparse
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import TransformStamped
from logicat_interfaces.msg import HwState, MissionState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

NAMES = {0: 'IDLE', 1: 'RUN', 2: 'FAULT'}


class Check(Node):
    def __init__(self):
        super().__init__('hardware_mock_check')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.hw = None
        self.mission = None
        self.create_subscription(HwState, '/hw/state', lambda m: setattr(self, 'hw', m), latched)
        self.create_subscription(MissionState, '/mission/state', lambda m: setattr(self, 'mission', m), latched)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.estop_pub = self.create_publisher(Empty, '/estop', 10)
        self.mission_pub = None  # created only with --hardware-only (no planning_master to clash with)
        self.srv = {n: self.create_client(Trigger, f'/hw/{n}') for n in ('start', 'stop', 'reset')}
        self.list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.send_tf = False
        self.create_timer(0.02, self.tf_tick)
        self.failures = 0

    def tf_tick(self):
        if not self.send_tf:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def call(self, client, req, timeout=8.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        f = client.call_async(req)
        end = time.time() + timeout
        while not f.done() and time.time() < end:
            time.sleep(0.02)
        return f.result()

    def trigger(self, name):
        r = self.call(self.srv[name], Trigger.Request())
        return (r.success, r.message) if r else (False, 'no answer')

    def controller_state(self, name):
        r = self.call(self.list_cli, ListControllers.Request())
        return next((c.state for c in r.controller if c.name == name), 'missing') if r else 'no answer'

    def switch(self, activate=(), deactivate=()):
        req = SwitchController.Request(activate_controllers=list(activate), deactivate_controllers=list(deactivate),
                                       strictness=SwitchController.Request.BEST_EFFORT)
        r = self.call(self.switch_cli, req)
        return bool(r and r.ok)

    def wait_hw(self, state, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.hw is not None and self.hw.state == state:
                return True
            time.sleep(0.05)
        return False

    def wait_mission(self, state, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.mission is not None and self.mission.state == state:
                return True
            time.sleep(0.05)
        return False

    def step(self, row, ok, detail):
        self.failures += 0 if ok else 1
        print(f'[{"PASS" if ok else "FAIL"}] {row:4s} {detail}', flush=True)

    def faults(self):
        return ', '.join(f'{f.code} {f.detail}' for f in self.hw.faults) if self.hw else '-'


def fake_mission(state, code='', recoverable=True):
    m = MissionState(state=state, recoverable=recoverable)
    m.fault.code = code
    m.fault.detail = 'hardware_mock_check fake' if code else ''
    m.state_line = 'fake mission state from hardware_mock_check'
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hardware-only', action='store_true',
                    help='mission_node runs without planning_master: skip W3/G1, check H3 and H5')
    opt = ap.parse_args()
    rclpy.init()
    n = Check()
    if opt.hardware_only:
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.mission_pub = n.create_publisher(MissionState, '/mission/state', latched)
    executor = SingleThreadedExecutor()
    executor.add_node(n)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    ok = n.wait_hw(HwState.IDLE, 20.0)
    n.step('init', ok, f'hardware state {NAMES.get(n.hw.state) if n.hw else "none"}')
    time.sleep(2.5)  # first controller list and joint states

    s, m = n.trigger('start')
    n.step('H2', not s and 'map -> odom' in m, f'start without map->odom refused: {m}')

    n.send_tf = True
    time.sleep(1.0)
    s, m = n.trigger('start')
    n.step('H1', s and n.wait_hw(HwState.RUN), f'start with map->odom: {m}')
    if not opt.hardware_only:
        n.step('W3', n.wait_mission(MissionState.SEARCH), f'mission followed RUN: {n.mission.state_line if n.mission else "-"}')

    n.send_tf = False
    ok = n.wait_hw(HwState.FAULT, 3.0)
    n.step('H4', ok and any(f.code == 'H06' for f in n.hw.faults), f'map->odom stopped -> FAULT: {n.faults()}')
    time.sleep(1.0)
    n.step('H4a', n.controller_state('diff_drive_controller') == 'inactive', 'diff_drive_controller deactivated in FAULT')
    if not opt.hardware_only:
        n.step('G1', n.wait_mission(MissionState.WAIT), f'mission -> WAIT: {n.mission.state_line if n.mission else "-"}')

    s, m = n.trigger('reset')
    n.step('H6', s and n.wait_hw(HwState.IDLE), f'reset: {m}')
    time.sleep(1.0)
    n.step('H6a', n.controller_state('diff_drive_controller') == 'active', 'diff_drive_controller active again')

    n.estop_pub.publish(Empty())
    ok = n.wait_hw(HwState.FAULT, 3.0)
    n.step('H4b', ok and any(f.code == 'H07' for f in n.hw.faults), f'estop -> FAULT: {n.faults()}')
    s, m = n.trigger('reset')
    n.step('H6b', s and n.wait_hw(HwState.IDLE), f'reset after estop: {m}')

    n.switch(deactivate=['joint_state_broadcaster'])
    ok = n.wait_hw(HwState.FAULT, 4.0)
    n.step('H4c', ok and any(f.code == 'H05' for f in n.hw.faults), f'joint_state_broadcaster off -> FAULT: {n.faults()}')
    time.sleep(1.5)
    s, m = n.trigger('reset')
    n.step('H7', not s, f'reset with the broadcaster still off refused: {m}')
    n.switch(activate=['joint_state_broadcaster'])
    time.sleep(2.5)
    s, m = n.trigger('reset')
    n.step('H6c', s and n.wait_hw(HwState.IDLE), f'reset after the broadcaster is back: {m}')

    if opt.hardware_only:
        n.send_tf = True
        time.sleep(1.0)
        s, m = n.trigger('start')
        ok = s and n.wait_hw(HwState.RUN)
        s, m2 = n.trigger('stop')
        n.step('H3', ok and s and n.wait_hw(HwState.IDLE), f'RUN -> stop -> IDLE: {m} / {m2}')

        s, m = n.trigger('start')
        ok = s and n.wait_hw(HwState.RUN)
        n.mission_pub.publish(fake_mission(MissionState.FAULT, 'F90', recoverable=False))
        ok = ok and n.wait_hw(HwState.FAULT, 3.0)
        n.step('H5', ok and any(f.code == 'F90' for f in n.hw.faults), f'unrecoverable mission F90 in RUN -> FAULT: {n.faults()}')
        n.mission_pub.publish(fake_mission(MissionState.WAIT))
        n.send_tf = False
        time.sleep(1.0)
        s, m = n.trigger('reset')
        n.step('H6d', s and n.wait_hw(HwState.IDLE), f'reset after the mission fault: {m}')

    s, m = n.trigger('stop')
    n.step('H3b' if opt.hardware_only else 'H3', not s, f'stop while IDLE refused: {m}')

    print(f'{n.failures} failed', flush=True)
    executor.shutdown()
    spinner.join(timeout=2.0)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if n.failures else 0)


if __name__ == '__main__':
    main()
