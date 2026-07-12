import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('arm_description')
    urdf = os.path.join(pkg, 'urdf', 'right_arm.urdf.xacro')
    rviz_config = os.path.join(pkg, 'rviz', 'arm.rviz')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf]), value_type=str)}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        # WSLg's d3d12 GL driver segfaults rviz2, so force Mesa software rendering.
        # (The "crash on pan" was NOT a rendering bug — it was a null current_tool_
        #  deref on key events; fixed by adding a Tools section to arm.rviz.)
        additional_env={'QT_QPA_PLATFORM': 'xcb', 'LIBGL_ALWAYS_SOFTWARE': '1'},
    )

    table_grid = Node(
        package='arm_description',
        executable='table_grid.py',
        output='screen',
    )

    return LaunchDescription([robot_state_publisher, rviz, table_grid])
