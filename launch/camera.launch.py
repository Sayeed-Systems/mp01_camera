from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('mp01_camera'),
        'config',
        'camera.yaml',
    ])

    return LaunchDescription([
        Node(
            package='mp01_camera',
            executable='camera_node',
            name='camera_node',
            parameters=[
                config,
                {'config_file': config},
            ],
            output='screen',
            emulate_tty=True,
            # camera_node terminates itself outright on a confirmed
            # driver hang rather than risk an unsafe in-process recovery
            # (see camera_node.py's hang watchdog) — respawn is what
            # actually turns that into a recovery instead of a
            # permanently dead camera subsystem.
            respawn=True,
            respawn_delay=1.0,
        ),
    ])
