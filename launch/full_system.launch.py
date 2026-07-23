r"""
Single entry point for the full mp01_camera acquisition stack.

Starts camera_node always, and — controlled by launch arguments —
camera_viewer_node (a native cv2 window, needs a real $DISPLAY) and/or
stream_server_node (a browser-viewable MJPEG stream, works headless).

Both the viewer and the stream server default to OFF. The stream
server used to default on (it works headless, so it was convenient),
but it is a live video feed off the vehicle — defaulting an
unauthenticated network listener to "on" in the configuration meant
for actual operation is the wrong default for anything flight-critical.
Turn it on explicitly when you actually want to watch the feed, and it
binds to localhost only unless you explicitly widen that too.

Examples
--------
Camera only — the production default:
    ros2 launch mp01_camera full_system.launch.py

Camera + browser stream, for a bench/debug session (localhost only):
    ros2 launch mp01_camera full_system.launch.py enable_stream:=true

Browser stream reachable from another machine, with a shared token:
    ros2 launch mp01_camera full_system.launch.py enable_stream:=true \\
        stream_bind_host:=0.0.0.0 stream_auth_token:=<something-secret>

Also pop a native window (needs $DISPLAY):
    ros2 launch mp01_camera full_system.launch.py enable_viewer:=true

A different rig, a different stream port:
    ros2 launch mp01_camera full_system.launch.py enable_stream:=true \\
        rig:=landing stream_port:=8081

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
        default_value='false',
        description=(
            "Start stream_server_node (browser-viewable MJPEG stream "
            "at http://<stream_bind_host>:stream_port/). Off by default: "
            "this is a live video feed off the vehicle, not something "
            "that should run unattended in a production configuration "
            "unless explicitly wanted."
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
    stream_bind_host_arg = DeclareLaunchArgument(
        'stream_bind_host', default_value='127.0.0.1',
        description=(
            "Interface the stream server binds to. Defaults to "
            "loopback-only — use an SSH tunnel/port-forward for remote "
            "viewing, or set this to 0.0.0.0 (ideally with "
            "stream_auth_token set) only if network exposure is "
            "genuinely intended."
        ),
    )
    stream_auth_token_arg = DeclareLaunchArgument(
        'stream_auth_token', default_value='',
        description=(
            "If set, the stream is only served to requests with a "
            "matching ?token=... query parameter. This is a "
            "convenience gate over plain HTTP, not real access control "
            "— pair with stream_bind_host:=127.0.0.1 and a tunnel "
            "wherever real security matters."
        ),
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
        # camera_node terminates itself outright on a confirmed driver
        # hang rather than risk an unsafe in-process recovery (see
        # camera_node.py's hang watchdog) — respawn is what actually
        # turns that into a recovery instead of a permanently dead
        # camera subsystem.
        respawn=True,
        respawn_delay=1.0,
        # Raises this node's own UDP send buffer so publishing ~900KB
        # images at 60fps doesn't overflow the OS-default ~208KB socket
        # buffer — see config/fastdds_large_image_profile.xml.
        additional_env=fastdds_env,
    )

    viewer_node = Node(
        package='mp01_camera',
        executable='camera_viewer_node',
        name='camera_viewer_node',
        parameters=[{'topic_namespace': rig_topic}],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('enable_viewer')),
        # Subscribes to the same large images camera_node publishes —
        # needs the matching receive-buffer profile to actually see
        # them at the published rate, not just camera_node's send side.
        additional_env=fastdds_env,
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
            'bind_host': LaunchConfiguration('stream_bind_host'),
            'auth_token': LaunchConfiguration('stream_auth_token'),
        }],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('enable_stream')),
        # Same reasoning as viewer_node above — this node subscribes to
        # the raw images too, before re-encoding them to MJPEG.
        additional_env=fastdds_env,
    )

    return LaunchDescription([
        rig_arg,
        enable_viewer_arg,
        enable_stream_arg,
        stream_port_arg,
        stream_fps_arg,
        stream_bind_host_arg,
        stream_auth_token_arg,
        camera_node,
        viewer_node,
        stream_node,
    ])
