"""
ghost_display.launch.py — RViz with the real robot plus a "ghost" overlay.

Standalone replacement for arm_description's display.launch.py (run one or
the other, not both): everything that launch starts, plus a second
semi-transparent robot model that follows /joint_commands instead of
/joint_states, so commanded vs. actual motion can be compared live.

  real  model: robot_state_publisher, frames  world, torso_link, …
  ghost model: robot_state_publisher, frames  ghost/world, ghost/torso_link, …
               (same xacro with the table stripped — two coincident table
               meshes would z-fight)
  world → ghost/world identity static TF pins the two trees together, so the
  ghost sits exactly on the real robot; ghost_state_node seeds the ghost from
  /joint_states so it also starts aligned before any command arrives.
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# Table pieces to remove from the GHOST model only (the real model keeps its
# table). Names must match arm_description/urdf/right_arm.urdf.xacro.
TABLE_ELEMENTS = ('world_to_table', 'table_link')


def _load_descriptions(urdf_path):
    """Return (full_xml, ghost_xml): the processed URDF, and a copy of it
    with the table joint/link removed."""
    full_xml = xacro.process_file(urdf_path).toxml()

    ghost_doc = xacro.process_file(urdf_path)
    robot = ghost_doc.documentElement
    for tag in ('joint', 'link'):
        for el in list(robot.getElementsByTagName(tag)):
            if el.getAttribute('name') in TABLE_ELEMENTS:
                el.parentNode.removeChild(el)
    return full_xml, ghost_doc.toxml()


def generate_launch_description():
    desc_pkg = get_package_share_directory('arm_description')
    ghost_pkg = get_package_share_directory('arm_ghost')
    urdf = os.path.join(desc_pkg, 'urdf', 'right_arm.urdf.xacro')
    rviz_config = os.path.join(ghost_pkg, 'rviz', 'arm_ghost.rviz')

    full_xml, ghost_xml = _load_descriptions(urdf)

    # ── Same three nodes as arm_description display.launch.py ────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': full_xml}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        # WSLg's d3d12 GL driver segfaults rviz2 — force Mesa software rendering
        # (same workaround as display.launch.py).
        additional_env={'QT_QPA_PLATFORM': 'xcb', 'LIBGL_ALWAYS_SOFTWARE': '1'},
    )

    table_grid = Node(
        package='arm_description',
        executable='table_grid.py',
        output='screen',
    )

    # ── Ghost overlay ─────────────────────────────────────────────────────────
    ghost_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ghost_state_publisher',
        parameters=[{'robot_description': ghost_xml,
                     'frame_prefix': 'ghost/'}],
        remappings=[('joint_states', '/ghost/joint_states'),
                    ('robot_description', '/ghost/robot_description')],
        output='screen',
    )

    # frame_prefix puts the ghost in its own TF tree rooted at ghost/world;
    # without this identity transform RViz cannot place it relative to world.
    ghost_anchor = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='ghost_world_anchor',
        arguments=['--frame-id', 'world', '--child-frame-id', 'ghost/world'],
        output='screen',
    )

    ghost_state = Node(
        package='arm_ghost',
        executable='ghost_state',
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher, rviz, table_grid,
        ghost_state_publisher, ghost_anchor, ghost_state,
    ])
