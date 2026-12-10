"""Nav2 planner_server alone (team nav2.yaml, Smac State Lattice) for the drive test: plans on the localize /map
and the robot TF, moves nothing. track_goal_cli.py nav X Y YAW asks it for a path and sends that to control."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    b = share('turtlebot3_manipulation_bringup')
    txt = open(os.path.join(b, 'config/nav2.yaml')).read().replace(
        '$(find-pkg-share turtlebot3_manipulation_bringup)', b).replace(
        'KEEPOUT_ZONE_ENABLED', 'false').replace('SPEED_ZONE_ENABLED', 'false')  # as nav2_bringup with use_*_zones false
    p = yaml.safe_load(txt)
    # same as slam_navigation.launch.py (default lethal_cost_threshold 65)
    p['global_costmap']['global_costmap']['ros__parameters']['lethal_cost_threshold'] = 65
    keep = {k: p[k] for k in ('planner_server', 'global_costmap')}
    out = tempfile.NamedTemporaryFile('w', prefix='drive_nav_planner_', suffix='.yaml', delete=False)
    yaml.safe_dump(keep, out, sort_keys=False)
    out.close()
    return LaunchDescription([
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[out.name]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_drive_plan',
             output='screen', parameters=[{'autostart': True, 'node_names': ['planner_server']}]),
    ])
