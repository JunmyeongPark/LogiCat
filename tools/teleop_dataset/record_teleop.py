"""ROS 2 텔레오퍼레이션 시연을 녹화하고 결과를 기록한다."""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import JointState

from teleop_schema import GOAL_TOPIC, JOINTS, LEADER_TOPIC, STATE_TOPIC, WRIST_TOPIC


def record(bag, topics):
    command = ["ros2", "bag", "record", "--disable-keyboard-controls", "--storage", "mcap",
               "--output", str(bag), "--topics", *topics]
    with subprocess.Popen(command, stdin=subprocess.DEVNULL, start_new_session=True) as process:
        try:
            input("토픽 구독 로그를 확인한 뒤 시연하세요. 종료하려면 Enter를 누르세요. ")
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                status = process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait()
                raise
    if status != 0:
        raise RuntimeError(f"rosbag2 recorder exited with status {status}")


def check_currents(message):
    if len(message.name) != len(message.effort) or len(set(message.name)) != len(message.name):
        raise ValueError("Follower JointState must have one effort value per unique joint")
    currents = dict(zip(message.name, message.effort))
    missing = [joint for joint in JOINTS if joint not in currents or not math.isfinite(currents[joint])]
    if missing:
        raise ValueError(f"Missing or non-finite follower current: {', '.join(missing)}")


def check_bag(bag, topics, state_topic=STATE_TOPIC):
    metadata = rosbag2_py.Info().read_metadata(str(bag), "mcap")
    counts = {item.topic_metadata.name: item.message_count for item in metadata.topics_with_message_count}
    missing = [topic for topic in topics if counts.get(topic, 0) == 0]
    if missing:
        raise ValueError(f"Required topics with no messages: {', '.join(missing)}")

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if types.get(state_topic) != "sensor_msgs/msg/JointState":
        raise ValueError(f"{state_topic} must use sensor_msgs/msg/JointState")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[state_topic]))
    while reader.has_next():
        _, data, stamp, _ = reader.read_next_ext()
        try:
            check_currents(deserialize_message(data, JointState))
        except ValueError as error:
            raise ValueError(f"{state_topic} at bag time {stamp} ns: {error}") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="단일 bag 경로 또는 세션 폴더")
    parser.add_argument("--session", action="store_true", help="한 폴더에 시연을 반복 녹화하고 변환")
    parser.add_argument("--external-topic", required=True, help="External RGB topic from the installed bringup")
    parser.add_argument("--wrist-topic", default=WRIST_TOPIC)
    parser.add_argument("--state-topic", default=STATE_TOPIC, help="Follower state topic, e.g. /joint_states for Waffle bringup")
    parser.add_argument("--task", required=True)
    parser.add_argument("--object", required=True, help="Object label for this episode")
    args = parser.parse_args()

    if not args.object.strip() or not args.task.strip():
        parser.error("object and task must be non-empty")
    topics = [args.state_topic, GOAL_TOPIC, args.wrist_topic, args.external_topic]
    if len(set(topics)) != len(topics):
        parser.error("required topics must be distinct")
    if args.bag.exists() and not args.session:
        parser.error(f"bag path already exists: {args.bag}")
    if args.session:
        record_session(args, topics)
        return
    input("녹화를 시작하려면 Enter를 누르세요. ")
    record_episode(args.bag, args, topics)


def record_episode(bag, args, topics):
    record(bag, topics + [LEADER_TOPIC])
    check_bag(bag, topics, args.state_topic)

    labels = {"s": "success", "f": "failure"}
    while (choice := input("시연이 성공했나요? 성공 s / 실패 f: ").strip().lower()) not in labels:
        print("s 또는 f를 입력하세요.")
    metadata = dict(task=args.task, object=args.object, result=labels[choice], wrist_topic=args.wrist_topic,
                    external_topic=args.external_topic, state_topic=args.state_topic)
    with (bag / "logicat_episode.json").open("x") as sidecar:
        json.dump(metadata, sidecar, indent=2, ensure_ascii=False)
        sidecar.write("\n")
    return labels[choice]


def record_session(args, topics):
    from bag_to_episode import DEFAULT_FPS, convert

    bags = args.bag / "bags"
    bags.mkdir(parents=True, exist_ok=True)
    used = []
    for directory in (bags, args.bag / "episodes"):
        for path in directory.glob("ep_*"):
            suffix = path.name[3:]
            if suffix.isascii() and suffix.isdecimal():
                used.append(int(suffix))
    episode = max(used, default=0) + 1
    while True:
        choice = input(f"에피소드 {episode:04d} 녹화 Enter / 세션 종료 q: ").strip().lower()
        if choice == "q":
            return
        if choice:
            continue
        bag = bags / f"ep_{episode:04d}"
        result = record_episode(bag, args, topics)
        output = convert(argparse.Namespace(
            run=args.bag, bag=bag, episode=episode, fps=DEFAULT_FPS,
            task=args.task, object=args.object, result=result, state_topic=args.state_topic,
            goal_topic=GOAL_TOPIC, wrist_topic=args.wrist_topic,
        ))
        print(f"저장 완료 {output}")
        episode += 1


if __name__ == "__main__":
    main()
