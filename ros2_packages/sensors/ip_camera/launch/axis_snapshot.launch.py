from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Senha: export AXIS_PASS='...' antes do launch (lida pelo proprio no).
    args = [
        DeclareLaunchArgument("host", default_value="192.168.2.188"),
        DeclareLaunchArgument("period", default_value="1.0",
                              description="Segundos entre fotos"),
        DeclareLaunchArgument("resolution", default_value="1920x1080"),
        DeclareLaunchArgument("compression", default_value="-1",
                              description="0-100, -1 = padrao da camera"),
        DeclareLaunchArgument("frame_id", default_value="camera_link"),
        DeclareLaunchArgument("topic", default_value="image_raw/compressed"),
        DeclareLaunchArgument("camera_info_topic", default_value="",
                              description='"" = nao publica CameraInfo'),
        DeclareLaunchArgument("hfov_deg", default_value="71.0"),
    ]
    node = Node(
        package="ip_camera",
        executable="snapshot_node",
        name="axis_snapshot",
        output="screen",
        parameters=[{
            "host": LaunchConfiguration("host"),
            "period": LaunchConfiguration("period"),
            "resolution": LaunchConfiguration("resolution"),
            "compression": LaunchConfiguration("compression"),
            "frame_id": LaunchConfiguration("frame_id"),
            "topic": LaunchConfiguration("topic"),
            "camera_info_topic": LaunchConfiguration("camera_info_topic"),
            "hfov_deg": LaunchConfiguration("hfov_deg"),
        }],
    )
    return LaunchDescription(args + [node])
