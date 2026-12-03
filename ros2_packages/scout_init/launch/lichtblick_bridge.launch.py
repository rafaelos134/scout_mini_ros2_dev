"""foxglove_bridge for Lichtblick (the web client runs in the separate
'lichtblick' container, http://localhost:8080).

  ros2 launch scout_init lichtblick_bridge.launch.py
  browser: http://<robot>:8080/?ds=foxglove-websocket&ds.url=ws://<robot>:8765

Parameters capability is OFF: on connect Lichtblick asks every node for its
parameters, and nodes that don't answer (scout_base, rslidar internals) block
the bridge for seconds, stalling all clients. Use 'ros2 param' instead.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('address', default_value='0.0.0.0',
                              description='0.0.0.0 = robot network too; 127.0.0.1 = this machine only'),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'address': LaunchConfiguration('address'),
                'capabilities': ['clientPublish', 'connectionGraph', 'services', 'assets'],
                'max_qos_depth': 100,
                'send_buffer_limit': 50000000,
            }],
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
