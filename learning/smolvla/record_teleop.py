"""Record one teleoperation episode with rosbag2 and a success/failure label."""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import JointState

from to_lerobot import JOINTS

STATE_TOPIC = "/follower/joint_states"
GOAL_TOPIC = "/follower/goal"
WRIST_TOPIC = "/camera/color/image_raw/compressed"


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
    parser.add_argument("bag", type=Path)
    parser.add_argument("--external-topic", required=True, help="External RGB topic from the installed bringup")
    parser.add_argument("--wrist-topic", default=WRIST_TOPIC)
    parser.add_argument("--state-topic", default=STATE_TOPIC, help="Follower state topic, e.g. /joint_states for Waffle bringup")
    parser.add_argument("--task", required=True)
    parser.add_argument("--object", choices=("can", "bottle", "carton"), required=True)
    args = parser.parse_args()

    topics = [args.state_topic, GOAL_TOPIC, args.wrist_topic, args.external_topic]
    if len(set(topics)) != len(topics):
        parser.error("required topics must be distinct")
    if args.bag.exists():
        parser.error(f"bag path already exists: {args.bag}")
    input("녹화를 시작하려면 Enter를 누르세요. ")
    record(args.bag, topics + ["/leader/joint_states"])
    check_bag(args.bag, topics, args.state_topic)

    labels = {"s": "success", "f": "failure"}
    while (choice := input("시연이 성공했나요? 성공 s / 실패 f: ").strip().lower()) not in labels:
        print("s 또는 f를 입력하세요.")
    metadata = dict(task=args.task, object=args.object, result=labels[choice], wrist_topic=args.wrist_topic,
                    external_topic=args.external_topic, state_topic=args.state_topic)
    with (args.bag / "logicat_episode.json").open("x") as sidecar:
        json.dump(metadata, sidecar, indent=2, ensure_ascii=False)
        sidecar.write("\n")


if __name__ == "__main__":
    main()
