from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    traj_gen = Node(
        package='arm_trajectory',
        executable='traj_gen',
        output='screen',
        emulate_tty=True,
    )

    traj_exec = Node(
        package='arm_trajectory',
        executable='traj_exec',
        output='screen',
    )

    return LaunchDescription([traj_gen, traj_exec])
