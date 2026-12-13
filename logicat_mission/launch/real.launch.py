"""Real robot, Legion side: mission_node + /detect server + control_master (2026-12-09 plan).

    ros2 launch logicat_mission real.launch.py                          # full mission
    ros2 launch logicat_mission real.launch.py hardware_only:=true      # H1-H7 check, nothing moves
    ros2 launch logicat_mission real.launch.py maze:=/path/maze.yaml    # maze values (viewpoints, bin_poses)
    ros2 launch logicat_mission real.launch.py vla:=true                # VLM classes in /detect, VLA picks

Runs on Legion with the Pi4 bringup (sensor drivers, ros2_control) and the localization (map_server + AMCL + gyro
odom, yawcomp_localization_kit) and collision_monitor already up. No Nav2 stack, no Cartographer while driving.
The /detect server (logicat_perception detect_server) and control (logicat_control control_master: TrackGoal for the
base, ArmGoal for the arm) are started when installed; a missing package is skipped with a warning.

vla:=true (default) also starts, with the SmolVLA venv python (vla_python), learning/smolvla/model_server.py (the policy loaded
once: /model/classify, /model/predict_chunk) and learning/smolvla/pick_server.py (/execute_pick), and sets
detect_server classifier:=vlm and control arm.pick_method:=vla.
"""
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def installed(package):
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def files(value):
    """Space-separated parameter files, empty for none."""
    return [f for f in value.split() if f]


def start(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    on = lambda name: arg(name).lower() == 'true'  # noqa: E731
    share = Path(get_package_share_directory('logicat_mission'))
    sim_time = {'use_sim_time': on('use_sim_time')}
    actions = []

    # Mission: config/mission.yaml, then the maze file (viewpoints, bin_poses, home_pose) overrides it.
    params = [str(share / 'config/mission.yaml')] + files(arg('maze')) + [sim_time]
    actions.append(Node(package='logicat_mission', executable='mission_node', output='screen',
                        arguments=['--hardware-only'] if on('hardware_only') else [], parameters=params))
    if on('hardware_only'):
        return actions

    vla = on('vla')
    if vla:   # model server + VLA pick server, outside ROS packaging (they need the SmolVLA venv)
        smolvla = Path(arg('vla_dir')) if arg('vla_dir') else Path(__file__).resolve().parents[2] / 'learning/smolvla'
        py = arg('vla_python')
        actions.append(ExecuteProcess(cmd=[py, str(smolvla / 'model_server.py'), '--ros-args', '-p', f"model:={arg('vla_model')}"],
                                      output='screen', additional_env={'HF_HUB_OFFLINE': '1'}))
        pick_args = ['-p', f"image_topic:={arg('vla_image_topic') or arg('camera_ns') + '/color/image_raw/compressed'}"] + (
            ['-p', f"image_url:={arg('vla_image_url')}"] if arg('vla_image_url') else []) + (
            ['--params-file', arg('vla_pick_params')] if arg('vla_pick_params') else [])
        actions.append(ExecuteProcess(cmd=[py, str(smolvla / 'pick_server.py'), '--ros-args'] + pick_args,
                                      output='screen'))

    # Perception (/detect) and control (control_master: base motion from TrackGoal, arm from ArmGoal; 2026-12-09 plan).
    # control starts from its package config/control.yaml; the *_params files override it.
    for flag, package, executable, params_arg, base_config in (
            ('start_detect', 'logicat_perception', 'detect_server', 'detect_params', None),
            ('start_control', 'logicat_control', 'control_master', 'control_params', 'config/control.yaml')):
        if not on(flag):
            continue
        if not installed(package):
            actions.append(LogInfo(msg=f'[real.launch] {package} is not installed: {executable} not started'))
            continue
        base = [str(Path(get_package_share_directory(package)) / base_config)] if base_config else []
        if package == 'logicat_perception':   # before detect_params, so a params file can still name other topics
            ns = arg('camera_ns')
            base = [{'color_topic': f'{ns}/color/image_raw/compressed',
                     'depth_topic': f'{ns}/aligned_depth_to_color/image_raw/compressedDepth',
                     'info_topic': f'{ns}/color/camera_info',
                     # colour/depth only while /detect goals run: the relay sends them over Wi-Fi only to subscribers,
                     # and a constant stream delayed /scan, /odom and service answers (H05, 2026-12-11)
                     'image_subscription': 'on_demand'}]
        overrides = []
        if vla and package == 'logicat_perception':
            overrides = [{'classifier': 'vlm'}]
        if vla and package == 'logicat_control':
            overrides = [{'arm.pick_method': 'vla'}]
        actions.append(Node(package=package, executable=executable, output='screen',
                            parameters=base + files(arg(params_arg)) + overrides + [sim_time]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware_only', default_value='false',
                              description='Hardware state machine only (H1-H7): no planning_master, no servers'),
        DeclareLaunchArgument('maze', default_value='',
                              description='Parameter file(s) with the maze values, see config/maze.example.yaml'),
        DeclareLaunchArgument('start_detect', default_value='true',
                              description='Start logicat_perception detect_server (/detect)'),
        DeclareLaunchArgument('detect_params', default_value='', description='Parameter file(s) for detect_server'),
        DeclareLaunchArgument('start_control', default_value='true',
                              description='Start logicat_control control_master (TrackGoal, ArmGoal)'),
        DeclareLaunchArgument('control_params', default_value='', description='Parameter file(s) for control_master'),
        DeclareLaunchArgument('vla', default_value='true',
                              description='VLM classes in /detect and VLA picks (model_server + pick_server); '
                                          'false: ik picks (control.yaml arm.pick_method)'),
        DeclareLaunchArgument('vla_python', default_value=str(Path.home() / '.venvs/smolvla/bin/python')),
        DeclareLaunchArgument('vla_dir', default_value='', description='learning/smolvla of this checkout by default'),
        DeclareLaunchArgument('vla_model', default_value=str(
            Path.home() / 'vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model')),
        DeclareLaunchArgument('camera_ns', default_value='/camera/relay',
                              description='Wrist D435 topics for detect_server and pick_server: /camera/relay = the '
                                          'bringup 15 Hz relay (camera_relay_hz), /camera = every frame'),
        DeclareLaunchArgument('vla_image_topic', default_value='',
                              description='Wrist colour for the policy (compressed); empty = <camera_ns>/color/image_raw/compressed'),
        DeclareLaunchArgument('vla_pick_params', default_value='',
                              description='ROS params file for pick_server.py (e.g. hold_current_fraction); empty = defaults'),
        DeclareLaunchArgument('vla_image_url', default_value='',
                              description='MJPEG stream instead of the topic (tools/wrist_cam_mjpeg.py, as the dataset)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=start),
    ])
