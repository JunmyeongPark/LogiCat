"""Extract a teleoperation bag into the episode format consumed by to_lerobot.py."""

import argparse
from bisect import bisect_right
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage, JointState

from to_lerobot import JOINTS

DEFAULT_FPS = 10
NS_PER_SECOND = 1_000_000_000
MAX_GOAL_AGE_NS = 50_000_000


def joints(message):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        raise ValueError("Invalid JointState names or positions")
    positions = dict(zip(message.name, message.position))
    vector = np.array([positions[name] for name in JOINTS], dtype=np.float32)
    if not np.isfinite(vector).all():
        raise ValueError("Non-finite joint position")
    return vector


def read_bag(bag, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
    declared = {item.name: item.type for item in reader.get_all_topics_and_types()}
    expected = {
        topics[0]: ("sensor_msgs/msg/JointState", JointState),
        topics[1]: ("sensor_msgs/msg/JointState", JointState),
        topics[2]: ("sensor_msgs/msg/CompressedImage", CompressedImage),
    }
    for topic, (msg_type, _) in expected.items():
        if declared.get(topic) != msg_type:
            raise ValueError(f"{topic}: expected {msg_type}, found {declared.get(topic)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    streams = {topic: [] for topic in topics}
    while reader.has_next():
        topic, data, stamp, _ = reader.read_next_ext()
        message = deserialize_message(data, expected[topic][1])
        value = bytes(message.data) if topic == topics[2] else joints(message)
        streams[topic].append((stamp, value))
    return [sorted(streams[topic], key=lambda sample: sample[0]) for topic in topics]


def synchronize(streams, fps=DEFAULT_FPS):
    if any(not stream for stream in streams):
        raise ValueError("Every required topic must contain samples")
    state, action, wrist = streams
    stamps = [[stamp for stamp, _ in stream] for stream in streams]
    start = max(times[0] for times in stamps)
    end = min(times[-1] for times in stamps)
    frames = ((end - start) * fps) // NS_PER_SECOND + 1
    if frames < 2:
        raise ValueError(f"Less than two {fps} fps samples in shared recording interval")

    max_skew_ns = NS_PER_SECOND // (2 * fps)
    previous_wrist_index = -1
    for frame in range(frames):
        stamp = start + (frame * NS_PER_SECOND) // fps
        selected = []
        for i, (times, stream) in enumerate(zip(stamps, (state, action, wrist))):
            left = bisect_right(times, stamp) - 1
            # Commands are held until replaced. Observations use the nearest sample.
            nearest = left
            if i != 1 and left + 1 < len(times):
                if times[left + 1] - stamp < stamp - times[left]:
                    nearest = left + 1
            sample_stamp, value = stream[nearest]
            allowed_skew = MAX_GOAL_AGE_NS if i == 1 else max_skew_ns
            if abs(stamp - sample_stamp) > allowed_skew:
                raise ValueError(f"Stream {i} has no synchronized sample at bag time {stamp} ns")
            if i == 2:
                if nearest == previous_wrist_index:
                    raise ValueError(f"Wrist image would repeat at {fps} fps at bag time {stamp} ns")
                previous_wrist_index = nearest
            selected.append(value)
        yield selected


def convert(args):
    episodes = args.run / "episodes"
    episodes.mkdir(parents=True, exist_ok=True)
    target = episodes / f"ep_{args.episode:04d}"
    if target.exists():
        raise FileExistsError(target)
    streams = read_bag(args.bag, (args.state_topic, args.goal_topic, args.wrist_topic))
    with TemporaryDirectory(dir=episodes) as temp:
        directory = Path(temp)
        rgb = directory / "rgb"
        rgb.mkdir()
        states, actions = [], []
        for i, (state, action, encoded) in enumerate(synchronize(streams, args.fps)):
            image = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape != (480, 640, 3):
                raise ValueError(f"Frame {i}: expected decodable 640 × 480 RGB image")
            if not cv2.imwrite(str(rgb / f"{i:06d}.jpg"), image):
                raise OSError(f"Cannot write frame {i}")
            states.append(state)
            actions.append(action)
        np.savez(directory / "data.npz", state=states, action=actions)
        meta = dict(fps=args.fps, success=args.result == "success", task=args.task,
                    label=args.object, can_start=None, bag=str(args.bag.resolve()))
        (directory / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
        directory.rename(target)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--episode", type=int, required=True)
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS, help="Export rate (default: 10)")
    parser.add_argument("--task")
    parser.add_argument("--object", choices=("can", "bottle", "carton"))
    parser.add_argument("--result", choices=("success", "failure"))
    parser.add_argument("--state-topic")
    parser.add_argument("--goal-topic", default="/follower/goal")
    parser.add_argument("--wrist-topic")
    args = parser.parse_args()
    if not 1 <= args.fps <= NS_PER_SECOND:
        parser.error("--fps must be a positive rate representable in nanoseconds")
    sidecar = args.bag / "logicat_episode.json"
    metadata = json.loads(sidecar.read_text()) if sidecar.exists() else {}
    args.task = args.task or metadata.get("task")
    args.object = args.object or metadata.get("object")
    args.result = args.result or metadata.get("result")
    args.state_topic = args.state_topic or metadata.get("state_topic") or "/follower/joint_states"
    args.wrist_topic = args.wrist_topic or metadata.get("wrist_topic") or "/camera/color/image_raw/compressed"
    if not isinstance(args.task, str) or not args.task.strip():
        parser.error("an episode task is required")
    if args.object not in ("can", "bottle", "carton") or args.result not in ("success", "failure"):
        parser.error("an object and result are required in the sidecar or command line")
    if len({args.state_topic, args.goal_topic, args.wrist_topic}) != 3:
        parser.error("state, goal and wrist topics must be distinct")
    print(convert(args))


if __name__ == "__main__":
    main()
