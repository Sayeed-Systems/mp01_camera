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
        ),
    ])
