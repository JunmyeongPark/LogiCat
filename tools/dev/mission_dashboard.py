#!/usr/bin/env python3
"""State machine dashboard for real-robot tests: one rclpy node that serves mission_dashboard.html on 127.0.0.1.

Shows /hw/state (IDLE / RUN / FAULT, faults, warnings, battery), /mission/state, the /mission/events log and which
transition rows (S1, L11, H6, ...) have been passed, and calls /hw/start, /hw/stop, /hw/reset, /mission/reset.
The emergency stop button publishes std_msgs/Empty on /estop (H07: every action goal cancelled, wheel controller off,
latched until /hw/reset) at once, without a confirm dialog, also with --read-only.
Standard library + rclpy only (no rosbridge, no tornado). Every event, button call and watched log line is appended
to a jsonl file outside the repo, by default ~/GIT/LogiCat/mission_events_<date>_<time>.jsonl.

    source install/setup.bash            # plus the domain / peer settings of docs/real-robot-bringup.md 1
    python3 src/tools/dev/mission_dashboard.py [--port 8765] [--read-only] [--append FILE]
    -> open http://127.0.0.1:8765/

Row IDs and behaviours come from /mission/events (logicat_mission since 2026-12-09):
- every transition carries its row at the start of the reason, "S17: ...", "H1: /hw/start", "H4: monitor: ...";
- the refused rows H2 (/hw/start) and H7 (/hw/reset) are events with from_state == to_state;
- behaviours without a row of their own (straight move before replanning, straight approach, goal moved for the turn,
  ...) are mission events with from_state == to_state and the reason "act/<key>: <text>" (BEHAVIOURS keys).
Older mission builds have none of this: then the hardware row is worked out from the states (hw_row), and H2, H7
and the behaviours are read from the /rosout lines (patterns below). A refusal or behaviour that arrives both ways
is counted once. HwState.warnings entries "not ready: ..." (what would block /hw/start or /hw/reset) are shown apart.
The row list comes from the mission code, the row texts from docs/state-machine-design.md 9 and
docs/mission-flow.md, both read at start.
"""
import argparse
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from logicat_interfaces.msg import HwState, MissionEvent, MissionState
from rcl_interfaces.msg import Log
from sensor_msgs.msg import LaserScan
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]                      # .../LogiCat/src
WORKSPACE = SRC.parent                     # .../LogiCat (not a git repo: logs go here)
HTML = HERE / 'mission_dashboard.html'
HOST = '127.0.0.1'

HW_NAMES = {HwState.IDLE: 'IDLE', HwState.RUN: 'RUN', HwState.FAULT: 'FAULT'}
MS_NAMES = {MissionState.WAIT: 'WAIT', MissionState.SEARCH: 'SEARCH', MissionState.PATH_PLANNING: 'PATH_PLANNING',
            MissionState.PATH_TRACKING: 'PATH_TRACKING', MissionState.PICK: 'PICK', MissionState.PLACE: 'PLACE',
            MissionState.FAULT: 'FAULT', MissionState.DONE: 'DONE'}
TASK_NAMES = {0: 'NONE', 1: 'SEARCH_VIEWPOINT', 2: 'OBJECT', 3: 'BIN', 4: 'RETREAT', 5: 'HOME'}
PHASE_NAMES = {0: 'ROUTE', 1: 'DELIVER', 2: 'EXPLORE', 3: 'RETURN'}
MODE_NAMES = {0: 'NONE', 1: 'NORMAL', 2: 'APPROACH', 3: 'RETREAT'}
SERVICES = ('/hw/start', '/hw/stop', '/hw/reset', '/mission/reset')
ROW_RE = re.compile(r'^([A-Z]{1,2}\d{1,2}[a-z]?): (.*)$', re.S)
ACT_RE = re.compile(r'^act/([a-z_]+): (.*)$', re.S)   # behaviour event of planning_master (report_action)
NOT_READY = 'not ready: '                           # HwState.warnings prefix (hardware_state_machine.hpp)
SAME_WINDOW = 5.0                                   # s: an event and its /rosout line are one occurrence

# Mission rows: letter -> group (docs/state-machine-design.md 9.2.3, docs/mission-flow.md).
GROUPS = [('G', '전체'), ('W', 'WAIT'), ('S', 'SEARCH'), ('P', 'PATH_PLANNING'), ('K', 'PATH_TRACKING'),
          ('C', 'PICK'), ('L', 'PLACE'), ('R', 'FAULT 복구'), ('E', '탐색 끝·귀환'), ('X', '바꿔 들기·내려놓기'),
          ('H', '상위 Hardware')]
# Paths the fake-world regression never took (2026-12-07, 14 runs: 0 each): rows and behaviours to look for on a robot.
KEY_ROWS = ('S17', 'L10', 'L11')
# Behaviours that have no row of their own: key = "act/<key>" of the event (planning_master.cpp report_action),
# pattern = their /rosout line, for mission builds before the events carried them.
BEHAVIOURS = [
    dict(key='straight_replan', label='곧게 이동 후 재계획', key_path=True,
         text='벽·상자 앞 갇힘: 시작 0.30 m 안 충돌이고 제자리 반 바퀴가 안 되면 곧게 이동(전진 먼저) 뒤 같은 목표 재계획',
         pattern=r'no room to turn here \(wall or box\), drive'),
    dict(key='straight_approach', label='곧게 접근', key_path=True,
         text='시작 0.30 m보다 먼 곳에서 footprint 충돌: 돌기 → 직진 → 돌기 → 직진 경로로 대신 검사(요청당 1번)',
         pattern=r'check a straight approach instead'),
    dict(key='goal_moved', label='도착 뒤 목표 이동', key_path=True,
         text='도착 뒤 목표 방향 회전 원(0.333 m) 안에 기록 물체: 계획기에 주는 목표를 그 방향을 따라 옮김',
         pattern=r'^goal moved [0-9.]+ m along its heading'),
    dict(key='goal_turn_warn', label='목표 회전 원 경고', key_path=True,
         text='도착 뒤 회전 원 안 기록 물체를 옮겨도 못 비킴: 그대로 계획(회전이 물체를 쓸 수 있음)',
         pattern=r'turning circle at the goal and no move'),
    # main #19 (2026-12-09), after that regression: not taken in it either
    dict(key='reverse_out', label='들어온 길로 후진', key_path=True,
         text='곧게 이동해도 돌 자리가 없음(함 앞 주머니): 들어온 경로를 거꾸로 따라 반 바퀴 돌 수 있는 곳까지 후진한 뒤 재계획(한 번)',
         pattern=r'no room to turn here, back out [0-9]+ poses'),
    dict(key='straight_stuck_warn', label='곧게 이동 불가 경고', key_path=False,
         text='벽 앞 갇힘인데 곧게 이동해도 돌 자리가 없음',
         pattern=r'no straight move gives room to turn'),
    dict(key='clear_before_plan', label='계획 전 비키기', key_path=False,
         text='회전 원 안 기록 물체: 계획 전에 전진(앞이 막히면 후진)으로 비킴',
         pattern=r'm before planning$'),
    dict(key='putdown_backup', label='내려놓기 전 후진', key_path=False,
         text='회전 때문에 바닥에 내려놓기 전, 회전·후퇴가 물체를 안 쓸게 먼저 후진',
         pattern=r'^put-down: back up [0-9.]+ m first'),
]
for _b in BEHAVIOURS:
    _b['re'] = re.compile(_b['pattern'])
BEHAVIOUR_BY_KEY = {b['key']: b for b in BEHAVIOURS}


def load_catalog():
    """Row IDs from the mission code, row texts from the design docs. Missing files only leave texts out."""
    ids = set()
    for f in ('logicat_mission/src/state/mission_state_machine.cpp', 'logicat_mission/src/planning/planning_master.cpp'):
        try:
            ids |= set(re.findall(r'"([GWSPKCLREX]\d{1,2})"', (SRC / f).read_text(encoding='utf-8')))
        except OSError:
            pass
    ids |= {f'H{i}' for i in range(1, 8)}
    texts = {}

    def table_rows(text, source):
        for line in text.splitlines():
            m = re.match(r'^\|\s*([A-Z]{1,2}\d{1,2})\s*\|(.*)\|\s*$', line)
            if m and m.group(1) in ids and m.group(1) not in texts:
                cells = [c.strip().replace('`', '') for c in m.group(2).split('|')]
                texts[m.group(1)] = dict(text=' · '.join(c for c in cells if c and c != '–'), source=source)

    try:
        design = (SRC / 'docs/state-machine-design.md').read_text(encoding='utf-8')
        start, end = design.find('## 9.'), design.find('### 9.4')
        table_rows(design[start:end if end > start else None], 'state-machine-design.md 9')
    except OSError:
        pass
    try:
        table_rows((SRC / 'docs/mission-flow.md').read_text(encoding='utf-8'), 'mission-flow.md')
    except OSError:
        pass

    def order(i):
        letters = [g for g, _ in GROUPS]
        return (letters.index(i[0]) if i[0] in letters else 99, int(re.sub(r'\D', '', i)))

    rows = [dict(id=i, group=i[0], key_path=i in KEY_ROWS,
                 **texts.get(i, dict(text='(문서 표에 없음: 코드에만 있는 행)', source='')))
            for i in sorted(ids, key=order)]
    behaviours = [{k: v for k, v in b.items() if k != 're'} for b in BEHAVIOURS]
    return dict(rows=rows, groups=[dict(letter=g, label=lbl) for g, lbl in GROUPS], behaviours=behaviours,
                key_rows=list(KEY_ROWS))


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def hw_row(from_s, to_s, reason, code):
    """Hardware transition -> H row (docs/state-machine-design.md 9.3), for events without the row in the reason."""
    if to_s == HwState.RUN:
        return 'H1'
    if from_s == HwState.RUN and to_s == HwState.IDLE:
        return 'H3'
    if from_s == HwState.FAULT and to_s == HwState.IDLE:
        return 'H6'
    if to_s == HwState.FAULT:
        return 'H5' if ('mission unrecoverable' in reason or code.startswith('F')) else 'H4'
    return ''


class Dashboard(Node):
    def __init__(self, log_path, append, estop_topic):
        super().__init__('mission_dashboard')
        self.lock = threading.Lock()
        self.boot = uuid.uuid4().hex[:8]
        self.items = []            # events, refusals, behaviours, button calls (index = sequence number)
        self.row_counts = {}
        self.behaviour_counts = {}
        self.edges = {}            # (machine, from, to) -> count
        self.last = {}             # topic -> monotonic time of the last message
        self.hw = None
        self.mission = None
        self.net = dict(host='', rtt_ms=None, rtt_at=None, scan_ms=None)   # link to the robot (Pi)
        self.manual = None         # manual_executor prompt (tools/dev/manual_executor.py), None = not running
        self.recent = {}           # (row or behaviour key, text) -> monotonic time: event and /rosout line once
        self.log_path = log_path
        if append and log_path.exists():
            self.replay(log_path)
        self.log = open(log_path, 'a', encoding='utf-8', buffering=1)
        self.write(dict(kind='start', domain=os.environ.get('ROS_DOMAIN_ID', '0'), host=socket.gethostname(),
                        pid=os.getpid()))

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        reliable = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(HwState, '/hw/state', self.on_hw, latched)
        self.create_subscription(MissionState, '/mission/state', self.on_mission, latched)
        self.create_subscription(MissionEvent, '/mission/events', self.on_event, reliable)
        self.create_subscription(Log, '/rosout', self.on_log, reliable)
        self.clients_ = {s: self.create_client(Trigger, s) for s in SERVICES}
        self.estop_topic = estop_topic
        self.estop_pub = self.create_publisher(Empty, estop_topic, 10)
        self.create_subscription(String, '/manual_executor/prompt', self.on_manual, latched)
        # /scan is stamped on the Pi: receive time - stamp = transport delay + PC-Pi clock offset
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        threading.Thread(target=self.ping_loop, daemon=True).start()
        self.manual_pub = self.create_publisher(String, '/manual_executor/answer', 10)

    # ---- log file ---------------------------------------------------------------------------------------------
    def write(self, rec):
        rec = dict(wall=datetime.now().astimezone().isoformat(timespec='milliseconds'), **rec)
        self.log.write(json.dumps(rec, ensure_ascii=False) + '\n')
        return rec

    def replay(self, path):
        """--append: count what an earlier run of this file already saw, so a restart keeps the checklist."""
        for line in path.read_text(encoding='utf-8').splitlines():
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if rec.get('kind') in ('event', 'refused', 'behaviour', 'call'):
                rec['replayed'] = True
                self.add(rec)

    def add(self, rec):
        """Called with self.lock held, or from __init__ before the subscriptions exist."""
        rec['seq'] = len(self.items)
        self.items.append(rec)
        if rec.get('row'):
            self.row_counts[rec['row']] = self.row_counts.get(rec['row'], 0) + 1
        if rec.get('kind') == 'behaviour':
            self.behaviour_counts[rec['key']] = self.behaviour_counts.get(rec['key'], 0) + 1
        if rec.get('kind') == 'event':
            e = self.edges.setdefault(f"{rec['machine']}|{rec['from']}|{rec['to']}", dict(n=0, rows={}))
            e['n'] += 1
            if rec.get('row'):
                e['rows'][rec['row']] = e['rows'].get(rec['row'], 0) + 1

    # ---- subscriptions ----------------------------------------------------------------------------------------
    def first_seen(self, what, text):
        """Called with self.lock held. False if the same refusal / behaviour came the other way (event or /rosout)
        within SAME_WINDOW s."""
        now = time.monotonic()
        for k in [k for k, t in self.recent.items() if now - t > SAME_WINDOW]:
            del self.recent[k]
        if (what, text) in self.recent:
            return False
        self.recent[(what, text)] = now
        return True

    def on_hw(self, m):
        warnings = [w for w in m.warnings if not w.startswith(NOT_READY)]
        not_ready = [w[len(NOT_READY):] for w in m.warnings if w.startswith(NOT_READY)]
        with self.lock:
            self.last['/hw/state'] = time.monotonic()
            self.hw = dict(state=HW_NAMES.get(m.state, str(m.state)), battery=None if m.battery_voltage != m.battery_voltage
                           else round(float(m.battery_voltage), 2),
                           faults=[dict(code=f.code, detail=f.detail) for f in m.faults], warnings=warnings,
                           not_ready=not_ready, stamp=stamp_s(m.header))

    def on_scan(self, m):
        delay = (self.get_clock().now().nanoseconds - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)) / 1e6
        with self.lock:
            self.last['/scan'] = time.monotonic()
            old = self.net['scan_ms']
            self.net['scan_ms'] = delay if old is None else 0.8 * old + 0.2 * delay

    def ping_loop(self):
        """Round trip to the robot (first ROS_STATIC_PEERS entry) once a second, ICMP, in ms."""
        host = os.environ.get('ROS_STATIC_PEERS', '').replace(';', ' ').split()
        host = host[0] if host else ''
        with self.lock:
            self.net['host'] = host
        while host:
            rtt = None
            try:
                out = subprocess.run(['ping', '-n', '-c', '1', '-W', '1', host], capture_output=True, text=True,
                                     timeout=3).stdout
                m = re.search(r'time[=<]([\d.]+) ?ms', out)
                rtt = float(m.group(1)) if m else None
            except (OSError, subprocess.SubprocessError):
                pass
            with self.lock:
                self.net['rtt_ms'] = rtt
                if rtt is not None:
                    self.net['rtt_at'] = time.monotonic()
            time.sleep(1.0)

    def on_manual(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.manual = d

    def manual_answer(self, pid, key):
        """Answer the manual_executor pick/place prompt (same as a key press in its terminal)."""
        with self.lock:
            cur = (self.manual or {}).get('id')
        ok = bool(cur) and cur == pid and key in ('ok', 'f', 'c', 'x')
        if ok:
            self.manual_pub.publish(String(data=json.dumps(dict(id=pid, key=key))))
        label = {'ok': '성공', 'f': '실패', 'c': '불가', 'x': '모듈 오류'}.get(key, key)
        res = dict(success=ok, message=f'{pid}: {label}' if ok else f'기다리는 요청이 아님 ({pid})')
        with self.lock:
            rec = self.write(dict(kind='call', service='/manual_executor/answer', **res))
            self.add(rec)
        return rec

    def on_mission(self, m):
        with self.lock:
            self.last['/mission/state'] = time.monotonic()
            self.mission = dict(state=MS_NAMES.get(m.state, str(m.state)), phase=PHASE_NAMES.get(m.phase, str(m.phase)),
                                task=TASK_NAMES.get(m.task_kind, str(m.task_kind)), target_id=m.target_id,
                                attempt=m.attempt, mode=MODE_NAMES.get(m.tracking_mode, str(m.tracking_mode)),
                                found=m.objects_found, placed=m.objects_placed, goal=m.objects_goal,
                                fault=dict(code=m.fault.code, detail=m.fault.detail), recoverable=m.recoverable,
                                state_line=m.state_line, stamp=stamp_s(m.header))

    def on_event(self, m):
        hardware = m.machine == MissionEvent.MACHINE_HARDWARE
        names = HW_NAMES if hardware else MS_NAMES
        machine = 'hardware' if hardware else 'mission'
        frm, to = names.get(m.from_state, str(m.from_state)), names.get(m.to_state, str(m.to_state))
        reason, row = m.reason, ''
        act = None if hardware else ACT_RE.match(m.reason)
        r = ROW_RE.match(m.reason)
        if r:
            row, reason = r.group(1), r.group(2)
        elif hardware:
            row = hw_row(m.from_state, m.to_state, m.reason, m.fault.code)   # mission builds before 2026-12-09
        if act:
            key, text = act.group(1), act.group(2)
            b = BEHAVIOUR_BY_KEY.get(key, {})
            rec = dict(kind='behaviour', machine=machine, key=key, label=b.get('label', key), reason=text,
                       state_line=m.state_line, stamp=stamp_s(m.header))
            once = ('act/' + key, text)
        elif hardware and row in ('H2', 'H7'):
            rec = dict(kind='refused', machine=machine, row=row, reason=reason, **{'from': frm}, to=to,
                       fault=dict(code=m.fault.code, detail=m.fault.detail), stamp=stamp_s(m.header))
            once = (row, reason)
        else:
            rec = dict(kind='event', machine=machine, **{'from': frm}, to=to, row=row, reason=reason,
                       fault=dict(code=m.fault.code, detail=m.fault.detail), state_line=m.state_line,
                       stamp=stamp_s(m.header))
            once = None
        with self.lock:
            self.last['/mission/events'] = time.monotonic()
            if once is None or self.first_seen(*once):
                self.add(self.write(rec))

    def on_log(self, m):
        """Refusals and behaviours of mission builds whose events do not carry them (counted once, see first_seen)."""
        name = m.name.rsplit('.', 1)[-1]
        rec = once = None
        if name == 'hardware_state_machine':
            for prefix, row in (('start refused', 'H2'), ('reset refused', 'H7')):
                if m.msg.startswith(prefix):
                    state = self.hw['state'] if self.hw else ''
                    rec = dict(kind='refused', machine='hardware', row=row, reason=m.msg,
                               **{'from': state}, to=state, stamp=stamp_s(m))
                    once = (row, m.msg)
        elif name == 'planning_master':
            for b in BEHAVIOURS:
                if b['re'].search(m.msg):
                    rec = dict(kind='behaviour', machine='mission', key=b['key'], label=b['label'], reason=m.msg,
                               state_line=self.mission['state_line'] if self.mission else '', stamp=stamp_s(m))
                    once = ('act/' + b['key'], m.msg)
                    break
        with self.lock:
            self.last['/rosout'] = time.monotonic()
            if rec and self.first_seen(*once):
                self.add(self.write(rec))

    # ---- services ---------------------------------------------------------------------------------------------
    def call(self, service, timeout=8.0):
        client = self.clients_.get(service)
        if client is None:
            return dict(success=False, message=f'모르는 서비스 {service}')
        if not client.service_is_ready():
            res = dict(success=False, message='서비스 없음 (노드가 안 떠 있거나 도메인이 다름)')
        else:
            done = threading.Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout):
                future.cancel()
                res = dict(success=False, message=f'{timeout:.0f} s 안에 응답 없음')
            elif future.result() is None:
                res = dict(success=False, message=f'호출 실패: {future.exception()}')
            else:
                res = dict(success=bool(future.result().success), message=future.result().message)
        with self.lock:
            rec = self.write(dict(kind='call', service=service, **res))
            self.add(rec)
        return rec

    def estop(self):
        """Emergency stop: publish a few times at once (the hardware node latches the first one)."""
        subs = self.estop_pub.get_subscription_count()
        for i in range(3):
            self.estop_pub.publish(Empty())
            if i < 2:
                time.sleep(0.05)
        res = dict(success=subs > 0, message=f'{self.estop_topic} 3번 발행' + (
            f' (구독자 {subs})' if subs else ' — 구독자 없음: hardware_state_machine이 안 떠 있거나 도메인이 다름'))
        with self.lock:
            rec = self.write(dict(kind='call', service=self.estop_topic, **res))
            self.add(rec)
        return rec

    # ---- snapshot for the page --------------------------------------------------------------------------------
    def snapshot(self, since, boot):
        now = time.monotonic()
        with self.lock:
            start = since if boot == self.boot else 0
            items = self.items[start:]
            out = dict(boot=self.boot, next=len(self.items), reset=boot != self.boot,
                       domain=os.environ.get('ROS_DOMAIN_ID', '0'),
                       discovery=os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', ''),
                       static_peers=os.environ.get('ROS_STATIC_PEERS', ''),
                       log_path=str(self.log_path), hw=self.hw, mission=self.mission, manual=self.manual,
                       ages={t: round(now - v, 3) for t, v in self.last.items()},
                       net=dict(self.net, rtt_age=None if self.net['rtt_at'] is None
                                else round(now - self.net['rtt_at'], 1)),
                       rows=dict(self.row_counts), behaviours=dict(self.behaviour_counts),
                       edges={k: dict(n=v['n'], rows=dict(v['rows'])) for k, v in self.edges.items()},
                       items=items[-3000:])
        out['publishers'] = {t: self.count_publishers(t) for t in ('/hw/state', '/mission/state', '/mission/events')}
        out['services'] = {s: c.service_is_ready() for s, c in self.clients_.items()}
        return out


def make_handler(node, catalog, settings, port):
    allowed_hosts = {f'{HOST}:{port}', f'localhost:{port}'}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def send(self, code, body, ctype='application/json; charset=utf-8'):
            data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def host_ok(self):
            # DNS rebinding guard: only answer requests addressed to this machine's loopback name.
            return self.headers.get('Host', '') in allowed_hosts

        def do_GET(self):
            if not self.host_ok():
                return self.send(403, dict(error='host'))
            path, _, query = self.path.partition('?')
            if path in ('/', '/index.html'):
                try:
                    return self.send(200, HTML.read_bytes(), 'text/html; charset=utf-8')
                except OSError as e:
                    return self.send(500, dict(error=str(e)))
            if path == '/api/catalog':
                return self.send(200, dict(catalog, **settings))
            if path == '/api/state':
                q = dict(p.split('=', 1) for p in query.split('&') if '=' in p)
                try:
                    since = max(0, int(q.get('since', '0')))
                except ValueError:
                    since = 0
                return self.send(200, node.snapshot(since, q.get('boot', '')))
            return self.send(404, dict(error='not found'))

        def do_POST(self):
            # A custom header forces a CORS preflight, which this server never grants: other sites cannot press.
            if not self.host_ok() or self.headers.get('X-Dashboard') != '1':
                return self.send(403, dict(error='forbidden'))
            if self.path == '/api/estop':   # always allowed, also --read-only: stopping is never the risk
                return self.send(200, node.estop())
            if self.path == '/api/manual':
                if settings['read_only']:
                    return self.send(403, dict(success=False, message='--read-only: 버튼 꺼짐'))
                try:
                    n = int(self.headers.get('Content-Length', '0'))
                    body = json.loads(self.rfile.read(n) or b'{}')
                except ValueError:
                    return self.send(400, dict(error='bad request'))
                return self.send(200, node.manual_answer(str(body.get('id', '')), str(body.get('key', ''))))
            if self.path != '/api/call':
                return self.send(404, dict(error='not found'))
            if settings['read_only']:
                return self.send(403, dict(success=False, message='--read-only: 버튼 꺼짐'))
            try:
                n = int(self.headers.get('Content-Length', '0'))
                service = json.loads(self.rfile.read(n) or b'{}').get('service', '')
            except ValueError:
                return self.send(400, dict(error='bad request'))
            if service not in SERVICES:
                return self.send(400, dict(success=False, message=f'모르는 서비스 {service}'))
            return self.send(200, node.call(service))

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--log-dir', type=Path, default=WORKSPACE, help='jsonl folder (default: the workspace, outside the repo)')
    ap.add_argument('--append', type=Path, default=None, help='continue this jsonl file (counts what it already holds)')
    ap.add_argument('--read-only', action='store_true', help='no service buttons (the emergency stop stays)')
    ap.add_argument('--estop-topic', default='/estop', help='hardware_state_machine estop_topic (default /estop)')
    ap.add_argument('--expect-domain', default=None,
                    help='warn on the page when ROS_DOMAIN_ID is not this (e.g. the robot domain)')
    args = ap.parse_args()

    log_path = args.append or (args.log_dir.expanduser() / f'mission_events_{datetime.now():%Y-%m-%d_%H%M%S}.jsonl')
    try:
        log_path.resolve().relative_to(SRC)
        sys.exit(f'jsonl must stay outside the repo ({SRC}): {log_path}')
    except ValueError:
        pass

    # Python's own Ctrl+C handling, also when started in the background (SIGINT then arrives ignored); SIGTERM too.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = Dashboard(log_path, args.append is not None, args.estop_topic)
    catalog = load_catalog()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()

    settings = dict(read_only=args.read_only, expect_domain=args.expect_domain, estop_topic=args.estop_topic)
    try:
        server = ThreadingHTTPServer((HOST, args.port), make_handler(node, catalog, settings, args.port))
    except OSError as e:
        print(f'cannot open {HOST}:{args.port}: {e} (another dashboard running? try --port)', file=sys.stderr)
        ex.shutdown(timeout_sec=2.0)
        spinner.join(timeout=2.0)
        node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()
        sys.exit(1)
    server.daemon_threads = True
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    expect = '' if args.expect_domain in (None, domain) else f', expected {args.expect_domain}!'
    print(f'mission dashboard: http://{HOST}:{args.port}/  (ROS_DOMAIN_ID {domain}{expect}'
          f'{", read-only" if args.read_only else ""})')
    print(f'  log: {log_path}')
    print(f'  rows: {len(catalog["rows"])} ({sum(1 for r in catalog["rows"] if r["source"])} with doc text), '
          f'behaviours: {len(BEHAVIOURS)}', flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        with node.lock:
            node.write(dict(kind='stop'))
            node.log.close()
        ex.shutdown(timeout_sec=2.0)
        spinner.join(timeout=2.0)   # a spin thread still inside rclpy at exit aborts the process
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
