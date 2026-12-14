"""
Real-robot data-source bring-up for OpenAMRobot.

Composition that brings up everything the real hardware needs so the SAME Nav2 /
SLAM / docking stack runs as in simulation -- only the data source differs:

* sim  -> openamrobot_gazebo (Gazebo + gz_bridge) publishes /odom /scan /imu camera
* real -> THIS launch publishes the same topics from real hardware:
    - openamrobot_drivers   : micro-ROS agent (Teensy) + RPLIDAR via sllidar_ros2 (/scan;
                              lidar_model:=s3 = S3; default a1 = legacy (existing robot)
                              A1 until the S3 is mounted; passed through to the drivers)
    - openamrobot_perception: scan body filter (/scan_filtered) + camera
    - robot_localization EKF: wheels + IMU gyro-Z -> /odom + TF odom->base_link
    - measured static TFs for THIS unit (lidar mounted rotated 180 deg)

Use ``use_sim_time:=false`` downstream (real time). The navigation profile is the shared
``openamrobot_nav2/config/nav2_params.yaml`` (sim and real differ only by ``use_sim_time``).
For the full stack, prefer the top-level selector ``openamrobot_bringup bringup.launch.py``.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _static_tf(name, parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    """Build a static_transform_publisher Node (translation in m, rotation in rad)."""
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=name,
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
                   '--frame-id', parent, '--child-frame-id', child],
        output='screen')


def _include(pkg_share, rel, condition=None, launch_arguments=None):
    """Include another package's launch file by share path (optionally conditional)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', rel)),
        condition=condition, launch_arguments=launch_arguments)


def generate_launch_description():
    drivers = get_package_share_directory('openamrobot_drivers')
    perception = get_package_share_directory('openamrobot_perception')
    bringup = get_package_share_directory('openamrobot_bringup')
    ekf_params = os.path.join(bringup, 'config', 'ekf.yaml')

    return LaunchDescription([
        # use_camera:=false lightens the load (the IMX708 camera draws heavily on the Pi 5 ->
        # possible power brownout at startup). Set to false to test motors+lidar alone / weak
        # power supply.
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='Launches the IMX708 camera (false = no camera, reduced load).'),
        # Same choices/default as openamrobot_drivers; default a1 until the S3 is mounted.
        DeclareLaunchArgument(
            'lidar_model', default_value='a1', choices=['a1', 's3'],
            description=('Navigation LiDAR model passed to openamrobot_drivers: s3 = RPLIDAR S3 '
                         '(OpenAMRobot 2.0), a1 = RPLIDAR A1, legacy (existing robot).')),
        # D-10: the EKF reads the raw firmware IMU topic /imu/data_raw (2.0 base firmware).
        # The Gate A Teensy publishes /imu/data; select it explicitly for a Gate A run:
        #   ros2 launch openamrobot_bringup bringup.launch.py imu_topic:=/imu/data
        # The EKF input is set as a parameter, not by remapping the micro-ROS agent.
        DeclareLaunchArgument(
            'imu_topic', default_value='/imu/data_raw', choices=['/imu/data_raw', '/imu/data'],
            description=('IMU topic the EKF reads: /imu/data_raw = 2.0 base firmware (D-10), '
                         '/imu/data = Gate A Teensy.')),
        # --- real data sources (same topics the sim publishes from Gazebo) ---
        _include(drivers, 'drivers.launch.py',
                 launch_arguments={'lidar_model': LaunchConfiguration('lidar_model')}.items()),
        _include(perception, 'scan_body_filter.launch.py'),
        _include(perception, 'camera.launch.py',
                 condition=IfCondition(LaunchConfiguration('use_camera'))),
        # --- odometry fusion: wheels + IMU gyro-Z -> /odom + TF odom->base_link ---
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            parameters=[ekf_params, {'imu0': LaunchConfiguration('imu_topic')}],
            remappings=[('odometry/filtered', '/odom')],
            output='screen'),
        # --- measured static TFs for THIS unit ---
        # lidar, Gate A unit: 0.335 m ahead of the axle, 0.18 m up, mounted ROTATED 180 deg.
        # Kept for now: Alex decision 2026-10-12 moves lidar_link to the URDF only
        # (xyz 0.330 0 0.1247 since rev23, 0.124 before; yaw pi, STEP MMP.00.00.00.000),
        # but this real path starts
        # no robot_state_publisher yet, so removing this transform would leave
        # lidar_link without a publisher. Remove it once the real path loads the URDF.
        _static_tf('base_to_lidar', 'base_link', 'lidar_link',
                   x=0.335, z=0.18, yaw=3.14159),  # Gate A unit
        # Gate A unit: IMX708, MPU6500
        # imu: identity (only gyro-Z used, robust to the small physical tilt).
        _static_tf('base_to_imu', 'base_link', 'imu_link'),
        # base_footprint: identity (firmware odom child_frame_id = base_footprint).
        _static_tf('base_to_footprint', 'base_link', 'base_footprint'),
        # Gate A unit: IMX708, MPU6500
        # camera: 0.415 m ahead, 0.12 m up.
        _static_tf('base_to_camera', 'base_link', 'camera_link', x=0.415, z=0.12),
        # optical frame: ROS optical convention (z fwd, x right, y down).
        _static_tf('camera_to_optical', 'camera_link', 'camera_optical_frame',
                   roll=-1.5708, yaw=-1.5708),
    ])
