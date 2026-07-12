"""
Full bringup for the new architecture:

    commander ─► /joint_commands ─► driver ─► servos ─► /joint_states ─► RViz

Launches:
  • display.launch.py  (robot_state_publisher + RViz + table_grid)
  • a driver           (arm_driver on real hardware, or fake_driver in sim)
  • joint_input        (terminal commander → /joint_commands)

Args:
  use_fake:=true   use fake_driver (no hardware) instead of arm_driver
  port:=/dev/ttyUSB0   serial port for arm_driver
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_fake = LaunchConfiguration('use_fake')
    port     = LaunchConfiguration('port')

    display_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('arm_description'),
                'launch', 'display.launch.py',
            )
        )
    )

    # The one port owner (real hardware).
    arm_driver = Node(
        package='arm_hardware',
        executable='arm_driver',
        output='screen',
        parameters=[{'port': port}],
        condition=UnlessCondition(use_fake),
    )

    # No-hardware stand-in: echoes /joint_commands → /joint_states.
    fake_driver = Node(
        package='arm_hardware',
        executable='fake_driver',
        output='screen',
        condition=IfCondition(use_fake),
    )

    # A single commander. Swap for coord_input / servo_debug as you like —
    # just never run two commanders at once.
    joint_input = Node(
        package='arm_teleop',
        executable='joint_input',
        output='screen',
        prefix='xterm -title "Joint Teleop" -e',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_fake', default_value='false',
                              description='Use fake_driver instead of real arm_driver'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serial port for arm_driver'),
        display_launch,
        arm_driver,
        fake_driver,
        joint_input,
    ])
