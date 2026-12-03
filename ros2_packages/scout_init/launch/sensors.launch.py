"""Bring up all Scout Mini sensors (and optionally the base) with one command.

    ros2 launch scout_init sensors.launch.py
    ros2 launch scout_init sensors.launch.py rslidar:=false rviz:=true
    ros2 launch scout_init sensors.launch.py realsense:=false     # without the D455

Defaults: everything on (Livox, RoboSense, Axis camera, D455 color, base driver).
Just run:  ros2 launch scout_init sensors.launch.py
Turn something off with e.g. base:=false realsense:=false camera:=false.

The Axis camera password: $AXIS_PASS if set, otherwise the file ~/ros2_ws/.axis_pass
(local_mount/.axis_pass on the host, survives container recreation), otherwise 'scoutmini'.

The robot TF tree (base_link -> base_footprint, wheels) comes from the Scout
Mini URDF in scout_description via robot_state_publisher (description:=false
to disable). With base:=true the base driver adds odom -> base_link.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Axis camera frame. Not 'camera_link': that is the RealSense driver's default.
AXIS_FRAME = 'axis_camera_link'
# Optical frame of the Axis (z out of the lens, x right, y down): the images use it.
AXIS_OPTICAL_FRAME = 'axis_camera_optical_frame'

# RealSense D455: topics /robot1/D455_1/... (same names as the lapinha bags).
# The driver's root frame is <camera_name>_link.
RS_NAMESPACE = 'robot1'
RS_NAME = 'D455_1'
RS_FRAME = RS_NAME + '_link'


def generate_launch_description():
    scout_init_share = get_package_share_directory('scout_init')
    ip_camera_share = get_package_share_directory('ip_camera')
    scout_base_share = get_package_share_directory('scout_base')
    scout_description_share = get_package_share_directory('scout_description')
    realsense_share = get_package_share_directory('realsense2_camera')

    # Scout Mini URDF: defines base_link (center between the 4 wheels,
    # 0.178 m above the ground), base_footprint and the wheel links.
    urdf_path = os.path.join(scout_description_share, 'urdf', 'scout_mini',
                             'scout_mini.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    livox = LaunchConfiguration('livox')
    rslidar = LaunchConfiguration('rslidar')
    camera = LaunchConfiguration('camera')
    realsense = LaunchConfiguration('realsense')
    camera_mode = LaunchConfiguration('camera_mode')
    camera_period = LaunchConfiguration('camera_period')
    base = LaunchConfiguration('base')
    rviz = LaunchConfiguration('rviz')
    description = LaunchConfiguration('description')
    livox_viz = LaunchConfiguration('livox_viz')
    rslidar_config = LaunchConfiguration('rslidar_config')

    args = [
        DeclareLaunchArgument('livox', default_value='true',
                              description='Start the Livox MID-360 driver'),
        DeclareLaunchArgument('livox_viz', default_value='true',
                              description='Also publish /livox/points '
                                          '(PointCloud2 copy of /livox/lidar, '
                                          'for RViz)'),
        DeclareLaunchArgument('rslidar', default_value='true',
                              description='Start the RoboSense (rslidar_sdk) driver'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Start the Axis IP camera (needs AXIS_PASS)'),
        DeclareLaunchArgument('realsense', default_value='true',
                              description='Start the RealSense D455 (color only, depth optional, '
                                          f'/{RS_NAMESPACE}/{RS_NAME}/...)'),
        DeclareLaunchArgument('realsense_depth', default_value='false',
                              description='D455 depth stream (not recorded on the lapinha '
                                          'bags; off saves USB/CPU)'),
        DeclareLaunchArgument('rc', default_value='true',
                              description='Publish the RC transmitter state (CAN 0x241) '
                                          'on /scout/rc (sensor_msgs/Joy)'),
        DeclareLaunchArgument('ptz', default_value='true',
                              description='Apply the Axis PTZ pose at start and publish /axis/ptz'),
        DeclareLaunchArgument('ptz_pan', default_value='180.0',
                              description='Axis pan [deg]; the camera stops at +-179'),
        DeclareLaunchArgument('ptz_tilt', default_value='-15.0',
                              description='Axis tilt [deg], -90 .. 0'),
        DeclareLaunchArgument('ptz_zoom', default_value='1.0',
                              description='Axis zoom, 1 .. 9999'),
        DeclareLaunchArgument('camera_mode', default_value='snapshot',
                              description="'snapshot' (JPEG photos on "
                                          "/image_raw/compressed) or 'stream' "
                                          "(RTSP video on /image_raw)"),
        DeclareLaunchArgument('camera_period', default_value='1.0',
                              description='Seconds between photos in snapshot mode'),
        DeclareLaunchArgument('base', default_value='true',
                              description='Also start the Scout Mini base driver'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz'),
        DeclareLaunchArgument('description', default_value='true',
                              description='Publish the Scout Mini URDF TF tree '
                                          '(robot_state_publisher)'),
        DeclareLaunchArgument(
            'rslidar_config', default_value='',
            description='rslidar_sdk config.yaml path; empty uses '
                        'rslidar_sdk/config/config.yaml from the source tree'),
    ]

    # Livox MID-360: same launch used before FAST-LIO (CustomMsg on /livox/lidar).
    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(scout_init_share, 'launch', 'mid360_driver_launch.py')),
        condition=IfCondition(livox),
    )

    # RoboSense: node only (its start.py always opens RViz). Topics come from
    # config.yaml (/rslidar_points, /rslidar_packets, /rslidar_imu_data).
    rslidar_node = Node(
        package='rslidar_sdk',
        executable='rslidar_sdk_node',
        namespace='rslidar_sdk',
        output='screen',
        parameters=[{'config_path': rslidar_config}],
        condition=IfCondition(rslidar),
    )

    # Axis IP camera:
    #   snapshot -> JPEG every camera_period s on /axis/image_raw/compressed
    #               + approximate /axis/camera_info (71 deg HFOV, valid at zoom 1)
    #   stream   -> RTSP decoded at ~30 Hz on /axis/image_raw (raw, ~187 MB/s)
    camera_snapshot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ip_camera_share, 'launch', 'axis_snapshot.launch.py')),
        launch_arguments={'period': camera_period,
                          'frame_id': AXIS_OPTICAL_FRAME,
                          'topic': '/axis/image_raw/compressed',
                          'camera_info_topic': '/axis/camera_info'}.items(),
        condition=IfCondition(PythonExpression([
            "'", camera, "' == 'true' and '", camera_mode, "' == 'snapshot'"])),
    )
    camera_stream = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ip_camera_share, 'launch', 'axis.launch.py')),
        launch_arguments={'frame_id': AXIS_OPTICAL_FRAME,
                          'topic': '/axis/image_raw'}.items(),
        condition=IfCondition(PythonExpression([
            "'", camera, "' == 'true' and '", camera_mode, "' == 'stream'"])),
    )

    # RealSense D455: color 640x480@30, depth optional (off), IMU off.
    # Compressed variants (image_transport) are what the bags record.
    realsense_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_share, 'launch', 'rs_launch.py')),
        launch_arguments={
            'camera_namespace': RS_NAMESPACE,
            'camera_name': RS_NAME,
            'enable_color': 'true',
            'rgb_camera.color_profile': '640x480x30',
            'depth_module.depth_profile': '640x480x30',
            'enable_gyro': 'false',    # IMU da D455 desligada: usamos a do Livox (+ outras)
            'enable_accel': 'false',
            'pointcloud.enable': 'false',
        }.items(),
    )
    # forwarding=False: sem isso o rs_launch herda TODOS os argumentos deste launch e
    # enche o terminal de "Parameter '...' is not supported".
    realsense_launch = GroupAction(
        [realsense_include],
        forwarding=False,
        launch_configurations={'enable_depth': LaunchConfiguration('realsense_depth')},
        condition=IfCondition(realsense),
    )

    # RC transmitter sticks/switches, read from the CAN bus (listen only).
    rc_decoder_node = Node(
        package='scout_rc_decoder',
        executable='rc_decoder',
        output='screen',
        parameters=[{'can_interface': 'can0'}],
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(LaunchConfiguration('rc')),
    )

    # Axis PTZ: sets the default pose when the launch starts.
    ptz_node = Node(
        package='ip_camera',
        executable='ptz_node',
        output='screen',
        parameters=[{
            'pan': ParameterValue(LaunchConfiguration('ptz_pan'), value_type=float),
            'tilt': ParameterValue(LaunchConfiguration('ptz_tilt'), value_type=float),
            'zoom': ParameterValue(LaunchConfiguration('ptz_zoom'), value_type=float),
        }],
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(PythonExpression([
            "'", camera, "' == 'true' and '", LaunchConfiguration('ptz'), "' == 'true'"])),
    )

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(scout_base_share, 'launch', 'scout_mini_base.launch.py')),
        condition=IfCondition(base),
    )

    # Robot description: base_link and its fixed/wheel children from the URDF.
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        condition=IfCondition(description),
    )
    # scout_base_node does not publish /joint_states, so the (continuous)
    # wheel joints need zeros from here or their links never reach TF.
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        condition=IfCondition(description),
    )

    # Sensor mounting on the robot, measured from base_link (meters, radians;
    # x forward, y left, z up). Part of the robot description, so published
    # whenever description:=true, independent of which drivers are running.
    def mount_tf(child, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'base_link_to_{child}',
            arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                       '--roll', str(roll), '--pitch', str(pitch),
                       '--yaw', str(yaw),
                       '--frame-id', 'base_link', '--child-frame-id', child],
            condition=IfCondition(description),
        )

    sensor_tf_nodes = [
        # Livox MID-360: pitch -13 deg (negative pitch: front tilted up).
        mount_tf('livox_frame', 0.20, 0.0, 0.30, pitch=0.2268928),
        # RoboSense E1.
        mount_tf('rslidar', 0.27, -0.0325, 0.16),
        # RealSense D455: the driver's root frame (<camera_name>_link), which is
        # the depth origin, 47.5 mm from the center of the camera body. Mounted
        # upside down (roll 180 deg), so that origin is right of center (-y).
        mount_tf(RS_FRAME, 0.24, -0.0475, 0.23, roll=3.1415927),
        # Axis IP camera: fixed dome base. The moving part (axis_mount ->
        # axis_camera_link, from the real pan/tilt) is published by ptz_node,
        # only while the camera answers over IP.
        mount_tf('axis_mount', -0.10, 0.0, 0.24),
        # Optical frame under the moving camera body frame (standard ROS rotation).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='axis_camera_link_to_optical',
            arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963',
                       '--frame-id', AXIS_FRAME, '--child-frame-id', AXIS_OPTICAL_FRAME],
            condition=IfCondition(description),
        ),
    ]

    # Visualization-only PointCloud2 copy of the Livox CustomMsg. The driver
    # output (/livox/lidar) is untouched; FAST-LIO and bags keep using it.
    # Lazy: converts only while something subscribes to /livox/points.
    livox_converter_node = Node(
        package='livox_to_pointcloud2',
        executable='livox_to_pointcloud2_node',
        output='screen',
        parameters=[{'input_topic': '/livox/lidar',
                     'output_topic': '/livox/points'}],
        condition=IfCondition(PythonExpression([
            "'", livox, "' == 'true' and '", livox_viz, "' == 'true'"])),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(scout_init_share, 'config',
                                      'display_point_cloud_ROS2.rviz')],
        condition=IfCondition(rviz),
    )

    return LaunchDescription(
        args + [robot_state_publisher_node, joint_state_publisher_node]
        + sensor_tf_nodes
        + [livox_launch, livox_converter_node, rslidar_node, camera_snapshot, camera_stream,
                realsense_launch, base_launch, rc_decoder_node, ptz_node, rviz_node])
