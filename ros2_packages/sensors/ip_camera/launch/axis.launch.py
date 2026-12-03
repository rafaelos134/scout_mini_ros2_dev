import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Senha: $AXIS_PASS ou arquivo ~/ros2_ws/.axis_pass (local_mount/.axis_pass no host).
    passwd = os.environ.get("AXIS_PASS", "").strip()
    if not passwd:
        try:
            with open(os.environ.get("AXIS_PASS_FILE", os.path.expanduser("~/ros2_ws/.axis_pass"))) as f:
                passwd = f.read().strip()
        except OSError:
            pass
    passwd = passwd or "scoutmini"
    default_url = f"rtsp://root:{passwd}@192.168.2.188/axis-media/media.amp"

    url_arg = DeclareLaunchArgument(
        "rtsp_url", default_value=default_url,
        description="URL RTSP completa da camera (com usuario e senha)")
    frame_arg = DeclareLaunchArgument(
        "frame_id", default_value="camera_link")

    topic_arg = DeclareLaunchArgument("topic", default_value="image_raw")

    return LaunchDescription([
        url_arg,
        frame_arg,
        topic_arg,
        Node(
            package="ip_camera",
            executable="rtsp_node",
            name="axis_camera",
            output="screen",
            parameters=[{
                "rtsp_url": LaunchConfiguration("rtsp_url"),
                "frame_id": LaunchConfiguration("frame_id"),
                "topic": LaunchConfiguration("topic"),
            }],
        ),
    ])
