#!/usr/bin/env python3
"""Expand the simulation URDF and resolve meshes for Isaac's standalone importer."""
import argparse
import os
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
import xacro
from ament_index_python.packages import get_package_share_directory as share

parser = argparse.ArgumentParser()
parser.add_argument('output', type=Path)
parser.add_argument('--camera-mount-xyz', default='0.1061547 0 0.065')
parser.add_argument('--camera-mount-rpy', default='0 0 0')
parser.add_argument('--project3-cameras', action=argparse.BooleanOptionalAction, default=True,
                    help='손목 D435 사용(기본); --no-project3-cameras는 전방 D435 사용')
parser.add_argument('--repo-description', action='store_true', help='설치된 패키지 대신 이 저장소의 URDF·메시 사용')
parser.add_argument('--robot', choices=['team', 'mine'], default='team')
args = parser.parse_args()
# 빌드 전에도 저장소 메시를 찾도록 임시 ament 인덱스를 만든다.
prefix = None
if args.repo_description:
    prefix = tempfile.TemporaryDirectory()
    package = 'turtlebot3_manipulation_description'
    share_dir = Path(prefix.name) / 'share'
    index = share_dir / 'ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / package).touch()
    (share_dir / package).symlink_to(Path(__file__).resolve().parents[1] / package)
    os.environ['AMENT_PREFIX_PATH'] = prefix.name + os.pathsep + os.environ.get('AMENT_PREFIX_PATH', '')
model = Path(share('turtlebot3_manipulation_description')) / 'urdf/turtlebot3_manipulation.urdf.xacro'
root = ET.fromstring(xacro.process_file(str(model), mappings={
    'project3_cameras': str(args.project3_cameras).lower(),
    'wrist_d435': str(args.project3_cameras).lower(), 'robot': args.robot, 'use_sim': 'true', 'camera_mount_xyz': args.camera_mount_xyz,
    'camera_mount_rpy': args.camera_mount_rpy}).toxml())
for control in root.findall('ros2_control'):
    root.remove(control)
for mesh in root.findall('.//mesh'):
    pkg, path = mesh.get('filename').removeprefix('package://').split('/',1)
    file = (Path(share(pkg)) / path).resolve(strict=True)
    mesh.set('filename', str(file))
args.output.parent.mkdir(parents=True, exist_ok=True)
ET.ElementTree(root).write(args.output, encoding='utf-8', xml_declaration=True)
