"""OpenMANIPULATOR-X joint ordering and ROS topic defaults for teleop capture."""

import xml.etree.ElementTree as ET

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]
LEADER_TOPIC = "/leader/joint_states"
STATE_TOPIC = "/follower/joint_states"
GOAL_TOPIC = "/follower/goal"
WRIST_TOPIC = "/camera/color/image_raw/compressed"


def state_from_joint_states(names, positions):
    values = dict(zip(names, positions))
    return np.array([values[joint] for joint in JOINTS], dtype=np.float32)


def urdf_limits(path):
    limits = {joint.get("name"): joint.find("limit") for joint in ET.parse(path).getroot().iter("joint")}
    lower = np.array([float(limits[joint].get("lower")) for joint in JOINTS])
    upper = np.array([float(limits[joint].get("upper")) for joint in JOINTS])
    return lower, upper
