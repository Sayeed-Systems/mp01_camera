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
    fastdds_profile = PathJoinSubstitution([
        FindPackageShare('mp01_camera'),
        'config',
        'fastdds_large_image_profile.xml',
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
            # Raises this node's own UDP send buffer so publishing
            # ~900KB images at 60fps doesn't overflow the OS-default
            # ~208KB socket buffer — see fastdds_large_image_profile.xml
            # for the full diagnosis. Subscribers need the same profile
            # on their own end to receive at the full published rate.
            additional_env={'FASTRTPS_DEFAULT_PROFILES_FILE': fastdds_profile},
        ),
    ])
