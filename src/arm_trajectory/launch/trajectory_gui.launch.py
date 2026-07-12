"""
trajectory_gui.launch.py — GUI trajectory planner with ghost preview.

Runs:
  traj_gui         Tk planner (checkbox: real arm vs ghost-only preview)
  traj_exec        the normal executor: /arm_trajectory/waypoints → /joint_commands
  ghost_traj_exec  the SAME executable remapped onto the ghost topics:
                   /ghost/arm_trajectory/waypoints → /ghost/joint_commands
                   so previews replay with identical trapezoidal timing but
                   only move the ghost model.

The ghost model itself comes from arm_ghost's ghost_display.launch.py — run
that (instead of plain display.launch.py) to see the preview.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    traj_gui = Node(
        package='arm_trajectory',
        executable='traj_gui',
        output='screen',
    )

    traj_exec = Node(
        package='arm_trajectory',
        executable='traj_exec',
        output='screen',
    )

    ghost_traj_exec = Node(
        package='arm_trajectory',
        executable='traj_exec',
        name='ghost_traj_exec',
        remappings=[('/arm_trajectory/waypoints', '/ghost/arm_trajectory/waypoints'),
                    ('/joint_commands', '/ghost/joint_commands')],
        output='screen',
    )

    return LaunchDescription([traj_gui, traj_exec, ghost_traj_exec])
