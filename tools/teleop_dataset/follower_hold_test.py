"""LogiCat 팔로워 한 대의 정지 유지와 제어 주기를 확인한다."""

import argparse
import csv
import math
import termios
from tempfile import NamedTemporaryFile
import time

import serial

from configure_opencr_teleop import configure, encode_config


LIMITS = (
    (-1.62, 1.62),
    (-1.7907078125, 1.5707963268),
    (-1.08, 1.3823007676),
    (-0.567, 2.083),
)
CAPS = (100, 180, 180, 60)


def receive(port, *, quiet=False):
    answer = port.readline().decode("ascii").strip()
    if answer and (not quiet or answer.startswith(("error=", "fault="))):
        print(answer, flush=True)
    return answer


def wait_for_support():
    # Read from the operator's terminal, independently of redirected standard input.
    try:
        with open("/dev/tty", "r+b", buffering=0) as terminal:
            while True:
                try:
                    termios.tcflush(terminal, termios.TCIFLUSH)
                    print("측정 종료. 팔을 받친 뒤 새로 Enter를 누르면 토크를 끕니다: ",
                          end="", flush=True)
                    confirmation = terminal.readline()
                    if confirmation == b"\n":
                        return True
                    if not confirmation:
                        break
                except KeyboardInterrupt:
                    print("\n토크를 유지합니다.", flush=True)
    except OSError:
        pass
    print("현장 터미널 입력을 확인할 수 없어 토크 해제 명령을 보내지 않았습니다.", flush=True)
    return False


def request_torque_release(port):
    if not wait_for_support():
        return
    print("현장 Enter 확인. 토크 해제 명령을 보냅니다.", flush=True)
    port.write(b"d")
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        if receive(port) == "disabled":
            return True
    raise RuntimeError("토크 해제 응답이 없습니다. 팔을 계속 받치고 현장에서 확인하세요.")


def get_reply(port, request, prefix, *, quiet=False):
    port.write(request)
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        answer = receive(port, quiet=quiet)
        if answer.startswith(prefix):
            return answer
        if answer.startswith(("error=", "fault=")):
            raise RuntimeError(answer)
    raise TimeoutError(f"{request!r}: 응답 없음")


def save_transitions(port, path):
    port.write(b"x")
    rows = []
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        reply = receive(port, quiet=True)
        if reply == "transition_end":
            break
        if reply.startswith("transition,"):
            _, phase, *fields = reply.split(",")
            if len(fields) != 18:
                raise ValueError("불완전한 제어 전환 프레임")
            rows.append([phase, *map(int, fields)])
    else:
        print("제어 전환 기록 응답 없음. 시작 구간 CSV는 보존했습니다.", flush=True)
        return
    with open(path, "x", newline="") as trace:
        writer = csv.writer(trace)
        writer.writerow(["phase", "cycle", "since_first_cycle_us", *(
            f"id{motor}_{field}" for motor in range(11, 15)
            for field in ("position_tick", "target_tick", "measured_raw", "requested_raw")
        )])
        writer.writerows(rows)
    print(f"제어 전환 기록: {path}", flush=True)


def log_sample(port, writer, phase, started):
    reply = get_reply(port, b"s", "state,", quiet=True)
    fields = [int(value) for value in reply.split(",")[1:]]
    if len(fields) != 15:
        raise ValueError("불완전한 5축 상태 프레임")
    writer.writerow([phase, round((time.monotonic() - started) * 1000, 2), *fields])
    return fields[::3]


def record_window(port, writer, phase, started, *, count=50):
    samples = []
    step = 0.02
    first = time.monotonic()
    for index in range(count):
        delay = first + index * step - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        samples.append(log_sample(port, writer, phase, started))
    time.sleep(max(0, first + count * step - time.monotonic()))
    return samples


def record_startup(port, writer, initial, started):
    samples = record_window(port, writer, "after_enable", started)
    peaks = [max(abs(ticks[i] - initial[i]) for ticks in samples) for i in range(5)]
    print(f"첫 1초 최대 위치 변화(tick, ID 11–15): {peaks}", flush=True)


def watchdog_trial(port, writer, started):
    ticks = log_sample(port, writer, "settled_before_goal", started)
    angles = [(tick - 2048) * math.tau / 4096 for tick in ticks[:4]]
    grip_span = (ticks[4] - 1586) / (3223 - 1586)
    if not 0 <= grip_span <= 1:
        raise ValueError("현재 그리퍼 위치가 시험 교정 범위 밖입니다.")
    grip = .019 - .029 * grip_span
    before = dict(item.split("=", 1) for item in get_reply(port, b"t", "status,").split(",")[1:])
    if before.get("holding") != "1" or "goal_timeouts" not in before:
        raise RuntimeError("목표 단절 계측이 있는 펌웨어에서 자세 유지 상태로 시작해야 합니다.")
    hold_reply = get_reply(port, b"j", "hold_targets,")
    hold_angles = [float(value) for value in hold_reply.split(",")[1:]]
    if len(hold_angles) != 4 or not all(map(math.isfinite, hold_angles)):
        raise ValueError("불완전한 4축 유지 목표")
    angles[1:] = hold_angles[1:]
    # Step the base yaw a small amount, away from its nearest limit.
    angles[0] += -.04 if angles[0] > 0 else .04
    print(f"정착 후 기준 ID 11={ticks[0]} tick, 목표={round(2048 + angles[0] * 4096 / math.tau)} tick", flush=True)
    values = ",".join(f"{value:.7f}" for value in [*angles, grip])
    for sequence in range(1, 11):
        get_reply(port, f"g{sequence},{values}\n".encode("ascii"), f"goal_ack,{sequence}")
        log_sample(port, writer, "goal_stream", started)
        time.sleep(.03)
    samples = record_window(port, writer, "after_goal_stream", started)
    after = dict(item.split("=", 1) for item in get_reply(port, b"t", "status,").split(",")[1:])
    delta = [current - start for current, start in zip(samples[-1], ticks)]
    print(f"정착 자세 대비 전송 중단 1초 뒤 변화(tick, ID 11–15): {delta}", flush=True)
    if (after.get("enabled") != "1" or after.get("holding") != "1"
            or int(after["goal_cycles"]) <= int(before["goal_cycles"])
            or int(after["goal_timeouts"]) != int(before["goal_timeouts"]) + 1):
        raise RuntimeError("목표 추종 뒤 한 번의 자세 유지 전환을 확인하지 못했습니다.")
    print("목표 수신 후 명령 단절로 자세 유지에 전환했습니다.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--watchdog", action="store_true",
                        help="베이스 관절에 0.04 rad 차이의 목표를 보낸 뒤 전송을 중단")
    args = parser.parse_args()
    settings = {
        "role": "follower",
        "goal_timeout_ms": 100,
        "gripper": {"open_tick": 1586, "closed_tick": 3223, "current_raw": 60},
        "axes": [
            dict(lower=lower, upper=upper, margin=.05, kp=.2, kd=.01,
                 coulomb=0, viscous=0, ampere_per_nm=2.3 / 4.1,
                 current_limit_raw=cap, gravity_scale=1, zero_tick=2048, sign=1)
            for (lower, upper), cap in zip(LIMITS, CAPS)
        ],
    }
    with (
        serial.Serial("/dev/ttyACM0", 115200, timeout=.25, write_timeout=1, exclusive=True) as port,
        NamedTemporaryFile(mode="w", newline="", dir="/tmp", prefix="logicat-follower-startup-",
                           suffix=".csv", delete=False) as trace,
    ):
        print(configure(port, encode_config(settings)), flush=True)
        prompt = "활성화 1초 후 베이스 관절에 0.04 rad 차이의 목표를 보냅니다. " if args.watchdog else ""
        input(prompt + "팔로워 시험을 시작하려면 Enter. 측정 중단은 Ctrl+C: ")
        print(f"시작 구간 기록: {trace.name}", flush=True)
        writer = csv.writer(trace)
        writer.writerow(["phase", "elapsed_ms", *(
            f"id{motor}_{field}" for motor in range(11, 16)
            for field in ("position_tick", "velocity_raw", "current_raw")
        )])
        started = time.monotonic()
        initial = log_sample(port, writer, "before_enable", started)
        trace.flush()
        enable_confirmed = False
        try:
            port.write(b"e")
            deadline = time.monotonic() + 24
            while time.monotonic() < deadline:
                answer = receive(port)
                if answer == "enabled":
                    enable_confirmed = True
                    break
                if answer.startswith(("error=", "fault=")):
                    raise RuntimeError(answer)
            else:
                raise TimeoutError("활성화 응답 없음")
            record_startup(port, writer, initial, started)
            trace.flush()
            if args.watchdog:
                watchdog_trial(port, writer, started)
            else:
                record_window(port, writer, "hold_without_goal", started, count=100)
            port.write(b"t")
            status = receive(port)
            if not status.startswith("status,") or "enabled=1" not in status.split(","):
                raise RuntimeError(f"활성 상태를 확인할 수 없음: {status}")
            port.write(b"s")
            if not receive(port).startswith("state,"):
                raise RuntimeError("정지 상태 조회 실패")
        except KeyboardInterrupt:
            print("\n측정을 중단했습니다.", flush=True)
        finally:
            if request_torque_release(port) and enable_confirmed:
                save_transitions(port, trace.name.removesuffix(".csv") + "-transitions.csv")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError) as error:
        raise SystemExit(str(error)) from None
