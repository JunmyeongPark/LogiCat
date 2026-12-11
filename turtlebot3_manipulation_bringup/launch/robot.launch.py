"""Start the Waffle MPX controllers and the hardware for the selected backend."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# tools/ is not installed: found through the --symlink-install link of this file back to the source tree.
RELAY = Path(__file__).resolve().parents[2] / 'tools' / 'wrist_cam_throttle.py'


def cpp_tool(name):
    """Executable of the C++ port in logicat_pi_tools if that package is built in the sourced workspace, else None."""
    try:
        exe = Path(share('logicat_pi_tools')).parents[2] / 'lib/logicat_pi_tools' / name
    except Exception:  # noqa: BLE001 - package not installed
        return None
    return str(exe) if exe.is_file() else None


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    simulated = mode == 'isaac'
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': str(simulated).lower(),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'robot': arg('robot'),
        'project3_cameras': arg('project3_cameras'),
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
    }).toxml()
    clock = {'use_sim_time': simulated}
    # Controller manager rate. On the robot one read+write cycle takes about 40 ms (60 ms with a heartbeat,
    # 80-100 ms with an arm refresh) because each OpenCR transaction waits one firmware loop. A cycle that
    # overruns the period waits for the next period slot, so a fine 50 Hz grid gives the most cycles
    # (measured 21 Hz) while 20 Hz gave 14.8 Hz. Overrun warnings at 50 Hz are throttled by ros2_control.
    rate = {'update_rate': int(arg('hardware_update_rate')) if mode == 'hardware' else 50}
    config = str(Path(share('turtlebot3_manipulation_bringup')) / 'config/hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),
        # On the real robot, shutdown folds the arm (about 5 s) before releasing torque. Give it time
        # before launch escalates Ctrl+C to SIGTERM/SIGKILL.
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, config, rate],
             sigterm_timeout='20', sigkill_timeout='10'),
    ]
    if mode == 'hardware':
        controllers.append('imu_broadcaster')
        nodes.append(Node(package='coin_d4_driver', executable='single_coin_d4_node',
                          parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                                      {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]))
    # Start the D435 by default on the real robot. The camera driver can also wait for a device to appear.
    if mode == 'hardware' and arg('camera').lower() == 'true':
        nodes.extend([
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera', 'align_depth.enable': 'true', 'enable_sync': 'true',
                    # d435.yaml: colour JPEG quality 60 for the Wi-Fi link (see the file); stereo adds the emitter off.
                    'config_file': str(Path(share('turtlebot3_manipulation_bringup')) / 'config' /
                                       ('d435_stereo.yaml' if arg('stereo').lower() == 'true' else 'd435.yaml')),
                    'enable_infra1': arg('stereo'), 'enable_infra2': arg('stereo'),
                    # camera_fps: 30 colour + depth frames a second sent whole (~19 Mbit/s) filled the Wi-Fi to the PC and
                    # delayed /scan and /joint_states by ~0.5 s (H05, maze 2026-12-10). PC nodes now read /camera/relay
                    # (camera_relay_hz below), so 30 stays on the Pi.
                    'depth_module.infra_profile': f"640,480,{arg('camera_fps')}",
                    'depth_module.depth_profile': f"640,480,{arg('camera_fps')}",
                    'rgb_camera.color_profile': f"640,480,{arg('camera_fps')}",
                }.items()),
        ])
        # Team decision 2026-12-11: the camera runs at 30 fps (dataset exposure) and only matched colour/depth pairs
        # at camera_relay_hz cross the Wi-Fi under /camera/relay. PC nodes subscribe there, so the 30 fps topics stay
        # on the Pi (DDS sends a topic only to matched subscribers). Reliable publisher: also matches detect_server
        # image_reliability:=reliable.
        hz = float(arg('camera_relay_hz'))
        # C++ port (logicat_pi_tools, less Pi CPU) when built, else the Python tool
        relay_cpp = cpp_tool('wrist_cam_throttle')
        if hz > 0 and relay_cpp:
            nodes.append(ExecuteProcess(cmd=['nice', '-n', '10', relay_cpp, '--ros-args', '-p', 'ns:=/camera',
                                             '-p', 'out:=/camera/relay', '-p', f'hz:={hz}', '-p', 'reliable:=true'],
                                        output='screen'))
        elif hz > 0 and RELAY.is_file():
            nodes.append(ExecuteProcess(cmd=['nice', '-n', '10', 'python3', str(RELAY), '--ns', '/camera',
                                             '--out', '/camera/relay', '--hz', str(hz), '--reliable'],
                                        output='screen'))
        elif hz > 0:
            nodes.append(LogInfo(msg=f'[robot.launch] {RELAY} not found (build with --symlink-install): '
                                     'no /camera/relay'))
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', config, '--activate-as-group', '--switch-timeout', '120',
                                 '--controller-ros-args',
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu']))
    if mode == 'hardware':
        # /battery_state (sensor_msgs/BatteryState: voltage and OpenCR's percentage). Separate spawner: if the broadcaster
        # plugin is missing or fails, the driving and arm controllers above still come up.
        nodes.append(Node(package='controller_manager', executable='spawner',
                          arguments=['battery_state_broadcaster', '--param-file', config, '--switch-timeout', '120',
                                     '--controller-ros-args',
                                     '-r /battery_state_broadcaster/battery_state:=/battery_state']))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),
        DeclareLaunchArgument('camera', default_value='true', description='Start the RealSense D435 (hardware mode)'),
        DeclareLaunchArgument('stereo', default_value='false'),
        DeclareLaunchArgument('camera_fps', default_value='30', choices=['6', '15', '30'],
                              description='D435 colour/depth/infra frame rate at 640x480 (30 = the VLA dataset exposure)'),
        DeclareLaunchArgument('camera_relay_hz', default_value='15',
                              description='Colour/depth pairs a second republished under /camera/relay for the PC '
                                          '(tools/wrist_cam_throttle.py); 0 = no relay'),
        DeclareLaunchArgument('hardware_update_rate', default_value='50', description='Controller manager rate [Hz] in hardware mode'),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('robot', default_value='team', choices=['team', 'mine'],
                              description='Joint zero offsets of this robot (real-robot driver): team = joint1 pi/2, '
                                          'joint4 -0.733 rad; mine = none'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('project3_cameras', default_value='true'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        OpaqueFunction(function=start),
    ])
