"""Run Cartographer and Nav2 together so the robot can take Nav2 goals while the map is being built.

Cartographer publishes /map and the map -> odom TF, so Nav2 starts without AMCL and map_server.
Start the robot first: robot.launch.py on the real robot, or the Isaac setup with use_sim_time:=true.

Real robot profile (slow, never drives backward, no back-up recovery; the LiDAR cannot see behind the arm base):
  ... max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false
With reverse:=false the controllers never reverse and the trees have no BackUp, but the velocity smoother still
passes reverse commands down to retreat_speed (default 0.05 m/s): that is the mission's RETREAT, an explicit
/backup goal (docs/state-machine-design.md 4.2). retreat_speed:=0 blocks every reverse command, as before 2026-12-03.
The APPROACH controller (nav2.yaml Approach, 0.04 m/s, 0.2 rad/s) is capped by max_speed and max_turn too.
planner:=navfn replaces the Smac State Lattice planner (id GridBased, 3 cm primitives) with NavFn as before 2026-12-03.
stop_distance:=D (m, default 0 = off) adds a collision monitor "stop" zone D deep in front of the footprint: any
6 or more scan points in it zero the velocity command at once. Without it only the "approach" footprint acts,
which slows the robot so a collision stays 1.2 s away (at 0.08 m/s it starts about 10 cm before contact and
creeps closer). The stop zone also blocks turning in place while a wall is inside it.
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
    """Write config/nav2.yaml with the launch-argument overrides to a temporary file and return its path.

    Done in Python because RewrittenYaml cannot set list parameters (velocity_smoother.max_velocity)."""
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    bringup = Path(share('turtlebot3_manipulation_bringup'))
    p = yaml.safe_load((bringup / 'config/nav2.yaml').read_text())
    # The live Cartographer /map holds occupancy probabilities, not the 0/100 of a saved map: confident walls
    # come out at about 75, never 100. With the default lethal_cost_threshold (100) the static layer marks
    # them free and the global costmap loses every wall the LiDAR obstacle layer cannot see. 65 matches
    # occupied_thresh of saved maps. It is a costmap-level parameter that the
    # static layer reads, not a static_layer parameter.
    p['global_costmap']['global_costmap']['ros__parameters']['lethal_cost_threshold'] = int(arg('lethal_cost_threshold'))

    speed, turn = float(arg('max_speed')), float(arg('max_turn'))
    reverse = arg('reverse').lower() == 'true'
    retreat = float(arg('retreat_speed'))
    if not 0.0 <= retreat <= 0.2:
        raise RuntimeError(f'retreat_speed {retreat} m/s must be within 0-0.2')
    follow = p['controller_server']['ros__parameters']['FollowPath']
    approach = p['controller_server']['ros__parameters']['Approach']
    smoother = p['velocity_smoother']['ros__parameters']
    follow['vx_max'] = speed
    follow['wz_max'] = turn
    approach['vx_max'] = min(approach['vx_max'], speed)
    approach['wz_max'] = min(approach['wz_max'], turn)
    smoother['max_velocity'] = [speed, 0.0, turn]
    # Before 2026-12-03 reverse:=false set this to 0.0, which also stopped /backup (behavior_server -> cmd_vel_nav
    # -> velocity_smoother): the RETREAT goal could not move at all.
    smoother['min_velocity'] = [-min(speed, 0.2) if reverse else -retreat, 0.0, -turn]
    if not reverse:
        follow['vx_min'] = 0.0
    p['behavior_server']['ros__parameters']['max_rotational_vel'] = min(turn, 1.0)  # Spin recovery
    stop = float(arg('stop_distance'))
    if stop > 0.0:
        cm = p['collision_monitor']['ros__parameters']
        front = 0.100   # footprint front edge in base_footprint (local_costmap footprint)
        half = 0.168    # footprint half width 0.158 + 1 cm
        cm['polygons'] = ['PolygonStop'] + [n for n in cm['polygons'] if n != 'PolygonStop']
        cm['PolygonStop'] = {
            'type': 'polygon', 'action_type': 'stop', 'min_points': 6, 'visualize': True,
            'polygon_pub_topic': 'polygon_stop', 'enabled': True,
            'points': f'[[{front + stop:.3f}, {half}], [{front + stop:.3f}, {-half}], [{front}, {-half}], [{front}, {half}]]'}
    # Obstacle padding override. nav2.yaml has 0.35 m / 5.0 for the maze with five boxes; Auto SLAM in
    # the empty maze was verified with 0.7 / 3.0. It must stay above the footprint's circumscribed radius
    # (0.263 m: corner -0.210, +-0.158), or MPPI and the planner lose the "possibly in collision" band.
    infl, scale = arg('inflation_radius').strip(), arg('cost_scaling').strip()
    if infl and float(infl) < 0.27:
        raise RuntimeError(f'inflation_radius {infl} m is below the robot circumscribed radius 0.263 m (+ margin)')
    for costmap in ('local_costmap', 'global_costmap'):
        layer = p[costmap][costmap]['ros__parameters']['inflation_layer']
        if infl:
            layer['inflation_radius'] = float(infl)
        if scale:
            layer['cost_scaling_factor'] = float(scale)
    planner = p['planner_server']['ros__parameters']
    if arg('planner') == 'navfn':
        # A copy: one dict under two keys is written as a YAML anchor + alias, and rcl refuses aliases (the Nav2
        # container died with "Failed to parse global arguments", 2026-12-03).
        planner['GridBased'] = copy.deepcopy(planner['GridBased_navfn'])
    if arg('backup').lower() != 'true':
        # Same recovery tree as Nav2's default, minus BackUp.
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            bringup / 'config/behavior_trees/navigate_to_pose_no_backup.xml')

    out = tempfile.NamedTemporaryFile('w', prefix='logicat_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(p, out, sort_keys=False)
    out.close()
    return out.name


def start(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    actions = []
    if LaunchConfiguration('start_cartographer').perform(context).lower() == 'true':
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('turtlebot3_manipulation_cartographer')) / 'launch/cartographer.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time, 'start_rviz': LaunchConfiguration('start_rviz')}.items()))
    if LaunchConfiguration('start_nav2').perform(context).lower() == 'true':
        # In Lyrical, navigation_launch.py has no lifecycle manager of its own (bringup_launch.py owns it),
        # so use bringup_launch.py with localization and the static map server turned off.
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
                'slam': 'false', 'use_localization': 'false', 'serve_static_map': 'false',
                'use_sim_time': use_sim_time, 'params_file': nav2_params(context),
                'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_cartographer', default_value='true',
                              description='Start Cartographer mapping on this host'),
        DeclareLaunchArgument('start_nav2', default_value='true',
                              description='Start the Nav2 control loop on this host'),
        DeclareLaunchArgument('lethal_cost_threshold', default_value='65',
                              description='Global costmap: /map cells at or above this value are obstacles'),
        DeclareLaunchArgument('start_rviz', default_value='false', description='Open the Cartographer RViz view'),
        DeclareLaunchArgument('max_speed', default_value='0.26', description='Forward speed limit [m/s]'),
        DeclareLaunchArgument('max_turn', default_value='1.82', description='Turn rate limit [rad/s]'),
        DeclareLaunchArgument('reverse', default_value='true', description='Allow the controller to drive backward'),
        DeclareLaunchArgument('planner', default_value='lattice', choices=['lattice', 'navfn'],
                              description='GridBased planner: Smac State Lattice (3 cm maps) or NavFn'),
        DeclareLaunchArgument('retreat_speed', default_value='0.05',
                              description='With reverse:=false: reverse speed the velocity smoother still passes, '
                                          'for /backup goals (RETREAT) [m/s]; 0 = no reversing at all'),
        DeclareLaunchArgument('backup', default_value='true', description='Keep the BackUp recovery behavior'),
        DeclareLaunchArgument('inflation_radius', default_value='',
                              description='Costmap obstacle inflation [m], both costmaps (empty: nav2.yaml, 0.35)'),
        DeclareLaunchArgument('cost_scaling', default_value='',
                              description='Inflation cost_scaling_factor (empty: nav2.yaml, 5.0)'),
        DeclareLaunchArgument('stop_distance', default_value='0.0',
                              description='Collision monitor stop zone depth in front of the footprint [m]; 0 = off'),
        OpaqueFunction(function=start),
    ])
