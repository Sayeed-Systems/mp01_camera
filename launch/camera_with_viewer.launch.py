from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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
    fastdds_env = {'FASTRTPS_DEFAULT_PROFILES_FILE': fastdds_profile}

    rig_arg = DeclareLaunchArgument(
        'rig',
        default_value='front',
        description=(
            "Rig name to display — must match an enabled entry "
            "under stereo_rigs in camera.yaml."
        ),
    )

    return LaunchDescription([
        rig_arg,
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
            respawn=True,
            respawn_delay=1.0,
            # Raises this node's own UDP send buffer so publishing
            # ~900KB images at 60fps doesn't overflow the OS-default
            # ~208KB socket buffer — see
            # config/fastdds_large_image_profile.xml.
            additional_env=fastdds_env,
        ),
        Node(
            package='mp01_camera',
            executable='camera_viewer_node',
            name='camera_viewer_node',
            parameters=[{
                'topic_namespace': ['/camera/', LaunchConfiguration('rig')],
            }],
            output='screen',
            emulate_tty=True,
            # Subscribes to the same large images — needs the matching
            # receive-buffer profile to see them at the published rate.
            additional_env=fastdds_env,
        ),
    ])
