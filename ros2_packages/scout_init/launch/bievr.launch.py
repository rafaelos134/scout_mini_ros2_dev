"""BIEVR-LIO on the Scout Mini.

    ros2 launch scout_init sensors.launch.py camera:=false base:=true   # terminal 1
    ros2 launch scout_init bievr.launch.py                              # terminal 2

TF design (same as FAST-LIO on the lapinha setup): two SEPARATE trees, never merged.
    base driver (base:=true):  odom       -> base_link     (wheel odometry, /odom)
    BIEVR-LIO:                 bievr_map  -> imu           (LIO odometry, /bievr_lio/odom)
The frame names differ on purpose (map.frame in scout_mid360.yaml), so base_link never
gets two parents and wheel odometry and LIO can run, and be recorded, at the same time.
Compare them through the topics, not through tf lookups.

urdf_viz:=true is for VISUALIZATION ONLY (no base driver): it adds a static
imu -> base_link so RViz (fixed frame bievr_map) draws the URDF moving with the LIO.
It makes base_link a child of imu, so it conflicts with base:=true. Never use it while
recording.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# base_link -> livox_frame, as in sensors.launch.py (MID-360 pitch -13 deg)
LIVOX_XYZ = (0.20, 0.0, 0.30)
LIVOX_PITCH = -0.2268928
# T_IMU_LIDAR translation from BIEVR-LIO/config/sensor_configs/scout_mid360.yaml
# (LiDAR origin in the IMU frame, rotation identity)
LIDAR_IN_IMU = (-0.011, -0.02329, 0.04412)


def imu_to_base_link():
    """Return (xyz, pitch) of base_link expressed in the imu frame."""
    c, s = math.cos(LIVOX_PITCH), math.sin(LIVOX_PITCH)

    def rot(v):  # rotation about y by LIVOX_PITCH
        return (c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2])

    def rot_inv(v):
        return (c * v[0] - s * v[2], v[1], s * v[0] + c * v[2])

    imu_in_livox = tuple(-x for x in LIDAR_IN_IMU)
    r = rot(imu_in_livox)
    imu_in_base = tuple(LIVOX_XYZ[i] + r[i] for i in range(3))
    base_in_imu = tuple(-x for x in rot_inv(imu_in_base))
    return base_in_imu, -LIVOX_PITCH


def generate_launch_description():
    scout_init_share = get_package_share_directory('scout_init')
    bievr_share = get_package_share_directory('bievr_lio_ros2')
    rviz = LaunchConfiguration('rviz')
    urdf_viz = LaunchConfiguration('urdf_viz')
    (x, y, z), pitch = imu_to_base_link()

    return LaunchDescription([
        DeclareLaunchArgument('sensor_config', default_value='scout_mid360'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('urdf_viz', default_value='false',
                              description='Visualization only: static imu->base_link. '
                                          'Conflicts with the base driver (odom->base_link).'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bievr_share, 'launch', 'process_topics.launch.py')),
            launch_arguments={'sensor_config': LaunchConfiguration('sensor_config'),
                              'rviz': 'false'}.items(),
        ),
        Node(
            condition=IfCondition(urdf_viz),
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_to_base_link',
            arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                       '--roll', '0', '--pitch', str(pitch), '--yaw', '0',
                       '--frame-id', 'imu', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(scout_init_share, 'rviz', 'bievr_scout.rviz')],
            condition=IfCondition(rviz),
        ),
    ])
