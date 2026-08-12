"""
Full bringup — REAL hardware + ghost overlay + traj2 approach commander +
record/playback + debug.

    commander(s) ─► /joint_commands ─► arm_driver ─► servos ─► /joint_states ─► RViz(+ghost)
                                                                    │
                                                       recorder ◄───┘

Launches:
  • ghost_display.launch.py  (robot_state_publisher + RViz + table_grid + a
                              semi-transparent "ghost" that follows /joint_commands,
                              so commanded vs. actual motion is visible live)
  • arm_driver               (REAL hardware; the sole owner of the USB port)
  • traj2 approach_input      (top-down approach commander, in its own xterm)
  • recordings.launch.py     (recorder_node + player_node: hand-guide a move,
                              save it, replay it through a PCHIP interpolant)
  • recordings gui           (Tk panel driving record/play/plot; set gui:=false
                              to drive them from `ros2 service call` instead)
  • servo_debug              (interactive debug console, in its own xterm)

⚠ THREE COMMANDERS: traj2, player_node and servo_debug ALL publish
  /joint_commands. Only ONE should actively drive joints at a time. Each is
  quiet unless you asked it to move — traj2 publishes only while a move is
  running, so it is safe to leave launched — but don't start a move on two of
  them at once, or the setpoint streams will fight and the arm will jitter
  between them. Use servo_debug for `read` / `torque` / `vel` (those go on
  separate topics and never conflict); don't use its `move`/`home` while
  another commander is mid-move.

⚠ RECORDING DROPS TORQUE: the GUI's Record button turns torque OFF so the arm
  can be hand-guided — support the arm before pressing it, it will go limp.
  Stop Rec turns torque back on.

Args:
  use_fake:=true            use fake_driver (no hardware) instead of arm_driver
  port:=/dev/ttyUSB0        serial port for arm_driver
  save_dir:=~/arm_recordings  where recordings are stored
  gui:=false                skip the Tk recordings panel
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
    save_dir = LaunchConfiguration('save_dir')
    gui      = LaunchConfiguration('gui')

    # RViz + robot model + table + ghost overlay (replaces plain display.launch.py).
    ghost_display = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('arm_ghost'),
                'launch', 'ghost_display.launch.py',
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

    # Primary commander: top-down approach (via a midpoint above the target).
    traj2 = Node(
        package='traj2',
        executable='approach_input',
        output='screen',
        prefix='xterm -title "traj2 Approach Input" -e',
    )

    # recorder_node (samples /joint_states at 20 Hz) + player_node (replays a
    # saved move onto /joint_commands). Reused as-is so the record/playback
    # rates live in one place.
    recordings = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('recordings'),
                'launch', 'recordings.launch.py',
            )
        ),
        launch_arguments={'save_dir': save_dir}.items(),
    )

    # Tk control panel for the two nodes above (record / play / plot / torque).
    # Needs save_dir too: the plot reads the JSON files directly.
    recordings_gui = Node(
        package='recordings',
        executable='gui',
        output='screen',
        parameters=[{'save_dir': save_dir}],
        condition=IfCondition(gui),
    )

    # Debug console. Use for read / torque / velocity; see the three-commander
    # warning above before driving joints from here while another is running.
    servo_debug = Node(
        package='arm_debug',
        executable='servo_debug',
        output='screen',
        prefix='xterm -title "Servo Debug" -e',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_fake', default_value='false',
                              description='Use fake_driver instead of real arm_driver'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serial port for arm_driver'),
        DeclareLaunchArgument('save_dir', default_value='~/arm_recordings',
                              description='Directory for recording JSON files'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Launch the Tk recordings control panel'),
        ghost_display,
        arm_driver,
        fake_driver,
        traj2,
        recordings,
        recordings_gui,
        servo_debug,
    ])
