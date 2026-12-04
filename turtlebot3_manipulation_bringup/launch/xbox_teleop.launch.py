"""Drive the base with an Xbox controller (Bluetooth).

game_controller_node reads the pad through SDL's standard layout, so the button numbers in
config/xbox_teleop.yaml do not depend on the kernel driver (the raw joy_node numbers do). teleop_twist_joy
turns /joy into TwistStamped cmd_vel, which diff_drive_controller requires. Hold LB to drive with the left
stick, add RB for turbo; releasing LB sends one zero command.

Run it on whichever host the pad is paired with: the PC (commands reach the robot over the network, so the
PC and Pi clocks must agree: diff_drive_controller drops commands stamped older than cmd_vel_timeout 0.5 s)
or the Pi. Needs the joy and teleop_twist_joy packages. Do not run it with Nav2: both publish cmd_vel.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = LaunchConfiguration('config')
    clock = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(Path(share('turtlebot3_manipulation_bringup'))
                                                           / 'config/xbox_teleop.yaml'),
                              description='Pad layout, speeds and joy parameters'),
        DeclareLaunchArgument('cmd_vel', default_value='cmd_vel', description='Velocity command topic'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='joy', executable='game_controller_node', name='xbox_joy',
             parameters=[config, clock]),
        Node(package='teleop_twist_joy', executable='teleop_node', name='xbox_teleop',
             parameters=[config, clock],
             remappings=[('cmd_vel', LaunchConfiguration('cmd_vel'))]),
    ])
