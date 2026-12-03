"""RViz with the Scout Mini model, TFs and sensors.

    ros2 launch scout_init sensors.launch.py    # terminal 1
    ros2 launch scout_init rviz.launch.py       # terminal 2
    ros2 launch scout_init rviz.launch.py fixed_frame:=odom

Only opens RViz: the model and the TFs come from sensors.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('scout_init'),
                          'rviz', 'scout.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('fixed_frame', default_value='base_link',
                              description="'base_link', or 'odom' to see the robot move "
                                          '(needs the base driver)'),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', config, '-f', LaunchConfiguration('fixed_frame')],
        ),
    ])
