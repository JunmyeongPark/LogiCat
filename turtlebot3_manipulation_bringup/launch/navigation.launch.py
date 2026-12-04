"""Nav2 on a saved map (map server + AMCL):  navigation.launch.py map:=/absolute/path/map.yaml

nvblox:=true adds the nvblox slice to the local costmap next to the 2D LDS obstacle layer (isaac_ros/README.md).
planner:=navfn replaces the Smac State Lattice planner (3 cm motion primitives) with NavFn, e.g. on
maps/isaac_room (5 cm): the lattice file must match the map resolution (config/lattice/README.md).
"""
import copy
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def nav2_params(context):
    """config/nav2.yaml with the launch-argument changes, written to a temporary file (as slam_navigation does).

    Until 2026-12-03 this was a ReplaceString on the local costmap's plugins line, which had to match it exactly."""
    p = yaml.safe_load((Path(share('turtlebot3_manipulation_bringup')) / 'config/nav2.yaml').read_text())
    if LaunchConfiguration('nvblox').perform(context).lower() == 'true':
        plugins = p['local_costmap']['local_costmap']['ros__parameters']['plugins']
        plugins.insert(plugins.index('inflation_layer'), 'nvblox_layer')
    planner = p['planner_server']['ros__parameters']
    if LaunchConfiguration('planner').perform(context) == 'navfn':
        # A copy: the same dict under two keys would be written as a YAML alias, which rcl refuses.
        planner['GridBased'] = copy.deepcopy(planner['GridBased_navfn'])
    out = tempfile.NamedTemporaryFile('w', prefix='logicat_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(p, out, sort_keys=False)
    out.close()
    return out.name


def start(context):
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
            'map': LaunchConfiguration('map'), 'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': nav2_params(context),
            'use_keepout_zones': 'false', 'use_speed_zones': 'false',
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nvblox', default_value='false'),
        DeclareLaunchArgument('map', description='Absolute path to the saved map YAML'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('planner', default_value='lattice', choices=['lattice', 'navfn'],
                              description='GridBased planner: Smac State Lattice (3 cm maps) or NavFn'),
        OpaqueFunction(function=start),
    ])
