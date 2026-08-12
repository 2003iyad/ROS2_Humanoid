from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    save_dir_arg = DeclareLaunchArgument(
        'save_dir',
        default_value='~/arm_recordings',
        description='Directory to store / load recording JSON files',
    )
    save_dir = LaunchConfiguration('save_dir')

    return LaunchDescription([
        save_dir_arg,

        Node(
            package='recordings',
            executable='recorder',
            name='recorder_node',
            parameters=[{
                'save_dir':  save_dir,
                'record_hz': 20.0,
            }],
            output='screen',
        ),

        Node(
            package='recordings',
            executable='player',
            name='player_node',
            parameters=[{
                'save_dir':        save_dir,
                # 100 Hz since the bus went to 1 Mbps: it matches arm_driver's
                # feedback rate 1:1, so each published setpoint lines up with a
                # measurement instead of falling between two. At 57600 the bus
                # couldn't carry it — a read+write cycle was ~30 ms of wire
                # time — which is why this sat at 50.
                'playback_hz':     100.0,
                'vel_limit_degps': 0.0,   # 0 = leave servo profile velocity as-is
            }],
            output='screen',
        ),
    ])
