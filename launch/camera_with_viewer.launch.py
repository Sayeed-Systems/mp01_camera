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
        ),
    ])
