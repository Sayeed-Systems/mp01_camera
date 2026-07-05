"""
Single entry point for the full mp01_camera acquisition stack.

Starts camera_node always, and — controlled by launch arguments —
camera_viewer_node (a native cv2 window, needs a real $DISPLAY) and/or
stream_server_node (a browser-viewable MJPEG stream, works headless).
The stream server is on by default since it works in every environment
without extra setup; the native viewer is off by default since it
requires a display.

Examples
--------
Just the camera + browser stream (the common case):
    ros2 launch mp01_camera full_system.launch.py

Also pop a native window (needs $DISPLAY):
    ros2 launch mp01_camera full_system.launch.py enable_viewer:=true

Camera only, no display of any kind:
    ros2 launch mp01_camera full_system.launch.py enable_stream:=false

A different rig, a different stream port:
    ros2 launch mp01_camera full_system.launch.py rig:=landing stream_port:=8081
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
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
            "Rig name to view/stream — must match an enabled entry "
            "under stereo_rigs in camera.yaml."
        ),
    )
    enable_viewer_arg = DeclareLaunchArgument(
        'enable_viewer',
        default_value='false',
        description=(
            "Start camera_viewer_node (native cv2 window). Requires a "
            "real $DISPLAY — leave false on a headless machine."
        ),
    )
    enable_stream_arg = DeclareLaunchArgument(
        'enable_stream',
        default_value='true',
        description=(
            "Start stream_server_node (browser-viewable MJPEG stream "
            "at http://<host>:stream_port/). Works headless."
        ),
    )
    stream_port_arg = DeclareLaunchArgument(
        'stream_port', default_value='8080',
        description="HTTP port for the live stream.",
    )
    stream_fps_arg = DeclareLaunchArgument(
        'stream_fps', default_value='30.0',
        description="Target frame rate for the live stream.",
    )

    rig_topic = ['/camera/', LaunchConfiguration('rig')]

    camera_node = Node(
        package='mp01_camera',
        executable='camera_node',
        name='camera_node',
        parameters=[
            config,
            {'config_file': config},
        ],
        output='screen',
        emulate_tty=True,
    )

    viewer_node = Node(
        package='mp01_camera',
        executable='camera_viewer_node',
        name='camera_viewer_node',
        parameters=[{'topic_namespace': rig_topic}],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('enable_viewer')),
    )

    stream_node = Node(
        package='mp01_camera',
        executable='stream_server_node',
        name='stream_server_node',
        parameters=[{
            'topic_namespace': rig_topic,
            'port': ParameterValue(
                LaunchConfiguration('stream_port'), value_type=int
            ),
            'target_fps': ParameterValue(
                LaunchConfiguration('stream_fps'), value_type=float
            ),
        }],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('enable_stream')),
    )

    return LaunchDescription([
        rig_arg,
        enable_viewer_arg,
        enable_stream_arg,
        stream_port_arg,
        stream_fps_arg,
        camera_node,
        viewer_node,
        stream_node,
    ])
