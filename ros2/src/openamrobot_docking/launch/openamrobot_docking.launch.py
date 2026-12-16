# SPDX-License-Identifier: MIT
"""
Docking pipeline bringup for the OpenAMRobot platform.

This is the docking layer ONLY — it does NOT start Gazebo, Nav2 or the
robot state publisher. The intended usage is to compose it on top of
the platform's running simulation:

    Terminal 1 :  ros2 launch openamrobot_gazebo gz_simulator.launch.py
    Terminal 2 :  ros2 launch openamrobot_nav2   sim_bringup_launch.py
    Terminal 3 :  ros2 launch openamrobot_docking openamrobot_docking.launch.py

What this launch starts:
  - apriltag_ros (sim variant)      — detects the 3-tag bundle (IDs 0/1/2)
                                       in `/rgb_image` and publishes one TF
                                       per tag:
                                         camera_optical_frame ->
                                         charging_dock_tag_{0,1,2}
  - detected_dock_pose_publisher    — reads map -> charging_dock_tag_1
                                       (the centre tag, docking target)
                                       and publishes /detected_dock_pose
                                       as PoseStamped at 10 Hz
  - docking_server (opennav_docking) — the action server /dock_robot and
                                       /undock_robot actually execute on
                                       (platform-sw#123). Its velocity output
                                       is remapped to cmd_vel_dock, so docking
                                       commands enter the twist_mux arbitration
                                       instead of publishing on the final
                                       /cmd_vel and bypassing collision_monitor.
  - dock_trigger (Python, bundle    — listens on /dock_trigger; on True,
    sequencer)                       runs the bundle docking sequence:
                                         1) NavigateToPose to staging
                                         2) camera-frame centring scan on
                                            the bundle midpoint
                                         3) estimate the dock surface
                                            normal from the outer tags'
                                            wide baseline (90 cm)
                                         4) pure-pursuit the normal axis
                                            in the camera/tag frame, with
                                            a re-verification step
                                         5) two-regime final approach:
                                            EMA-averaged axis far,
                                            axis-frozen visual servo on
                                            the centre tag near
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_trigger = LaunchConfiguration('launch_trigger')
    trigger_params = LaunchConfiguration('trigger_params')
    launch_docking_server = LaunchConfiguration('launch_docking_server')
    launch_camera_pipeline = LaunchConfiguration('launch_camera_pipeline')
    # The docking server's parameters live with the rest of the Nav2 config.
    nav2_params = PathJoinSubstitution(
        [FindPackageShare('openamrobot_nav2'), 'config', 'nav2_params.yaml']
    )

    # Make `model://apriltag_dock` resolvable by Gazebo.
    # The dock model lives in this package's share/models/ directory; we
    # add its parent (the package's share/) to GZ_SIM_RESOURCE_PATH so that
    # the world's <include><uri>model://apriltag_dock</uri></include> can
    # find it. This is also why the PBR <albedo_map> uses model:// — it
    # needs the model to be registered through GZ_SIM_RESOURCE_PATH or the
    # texture won't render in the camera sensor (Gazebo Harmonic quirk).
    docking_models_dir = os.path.join(
        get_package_share_directory('openamrobot_docking'),
        'models',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the /clock topic published by Gazebo.'
        ),
        DeclareLaunchArgument(
            'launch_trigger',
            default_value='true',
            description='Launch the bundle dock_trigger node.'
        ),
        DeclareLaunchArgument(
            'trigger_params',
            default_value=PathJoinSubstitution(
                [FindPackageShare('openamrobot_docking'),
                 'config', 'dock_trigger.yaml']
            ),
            description='Path to dock_trigger params YAML.'
        ),
        DeclareLaunchArgument(
            'launch_camera_pipeline', default_value='true',
            description='Start the camera->AprilTag->dock-pose pipeline (Gazebo bridge, '
                        'camera_info_sync, apriltag_ros, detected_dock_pose_publisher). False '
                        'starts only dock_trigger and the docking server, which is what a '
                        'deployment without a camera, and the hosted action-server check, need.'),
        DeclareLaunchArgument(
            'launch_docking_server',
            default_value='true',
            description=(
                'Launch the opennav_docking action server (/dock_robot, '
                '/undock_robot). Turn off only to run a docking-less stack.'
            )
        ),

        # Extend GZ_SIM_RESOURCE_PATH so Gazebo can find `model://apriltag_dock`
        # (referenced by walled_world.sdf via <include><uri>model://apriltag_dock</uri></include>).
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', docking_models_dir
        ),

        # ── Camera pipeline (how the image becomes tag TFs) ────────────────
        # 1. Gazebo renders the camera image (sensor declared in the robot URDF,
        #    openamrobot_description) and publishes it + a camera_info with the
        #    intrinsics (fx, fy, cx, cy, distortion). The image is RENDERED by
        #    Gazebo's 3D engine — not OpenCV.
        # 2. ros_gz_bridge turns the gz topics into ROS topics. The image is
        #    /rgb_image. camera_info needs the bridge below.
        # 3. apriltag_ros (started further down) consumes /rgb_image +
        #    /camera_info. Internally it uses OpenCV (cv_bridge to grayscale,
        #    cv::solvePnP for the pose) and publishes one TF per tag.
        # On a real robot only step 1 changes (a real camera driver replaces
        # Gazebo); steps 2-3 are identical.
        #
        # Bridge gz /camera_info -> ROS /camera_info.
        # apriltag_ros uses image_transport::CameraSubscriber, which derives
        # the camera_info topic from the image topic name (sibling at the
        # same namespace level). With the image remapped to /rgb_image at
        # the root, image_transport subscribes to /camera_info at the root.
        # Gazebo natively publishes a /camera_info gz topic — we just need
        # to bridge it. (Raj's bridge in openamrobot_gazebo only bridges
        # /camera/camera_info which isn't where image_transport looks.)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='camera_info_bridge',
            arguments=['/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(launch_camera_pipeline),
        ),

        # Gazebo image and CameraInfo streams can arrive at different rates.
        # AprilTag uses exact sync, so provide CameraInfo stamped per image.
        Node(
            package='openamrobot_docking',
            executable='camera_info_sync.py',
            name='camera_info_sync',
            parameters=[{
                'use_sim_time': use_sim_time,
                'image_topic': '/rgb_image',
                'camera_info_topic': '/camera_info',
                'synced_camera_info_topic': '/camera_info_synced',
            }],
            output='screen',
            condition=IfCondition(launch_camera_pipeline),
        ),

        # apriltag_ros (simulation variant) — subscribes to /rgb_image
        # and synced CameraInfo (via camera_info_sync above); publishes one
        # TF per tag of the bundle:
        # camera_optical_frame -> charging_dock_tag_{0,1,2}.
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare('openamrobot_docking'),
                     'launch', 'apriltag_sim.launch.yml']
                )
            ),
            condition=IfCondition(launch_camera_pipeline),
        ),

        # TF -> /detected_dock_pose bridge at 10 Hz.
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare('openamrobot_docking'),
                     'launch', 'detected_dock_pose_publisher.launch.py']
                )
            ),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
            condition=IfCondition(launch_camera_pipeline),
        ),

        # Bundle docking sequencer (multi-phase: centring scan → normal
        # estimation from outer tags → goto point on normal + re-verification
        # → two-regime final approach). Listens on /dock_trigger.
        Node(
            package='openamrobot_docking',
            executable='dock_trigger.py',
            name='dock_trigger',
            output='screen',
            # The LiDAR is mounted with yaw pi (lidar_joint), so scan angle 0 points backward.
            parameters=[trigger_params, {'use_sim_time': use_sim_time,
                                         'obstacle_scan_forward_angle': 3.14159}],
            condition=IfCondition(launch_trigger),
        ),

        # ── Docking action server ──────────────────────────────────────────
        # dock_trigger is a CLIENT of /dock_robot and /undock_robot: it sequences
        # the bundle approach and expects an action server to execute the dock /
        # undock motions. Until this node was added, nothing in any launch started
        # it, so both actions had zero servers (platform-sw#123) — docking could
        # never run, and any consumer that waits on those actions' goal status
        # (the stop-gate release condition, platform-sw#124) could never see one.
        #
        # Its parameters live in openamrobot_nav2's nav2_params.yaml under
        # `docking_server:` (dock_plugins, simple_charging_dock, controller...);
        # a params file is keyed by node name, so passing the whole file gives
        # this node exactly its own section and nothing else.
        # Remap its velocity output into the arbitration path. DockingServer
        # creates its publisher on the RELATIVE topic "cmd_vel" (upstream
        # nav2_docking/opennav_docking/src/docking_server.cpp:64), so launched at
        # the root namespace it would publish on the final /cmd_vel — alongside
        # collision_monitor and bypassing it. twist_mux takes docking at
        # priority 20 on cmd_vel_dock (twist_mux.yaml), so that is where it goes.
        # Without this remap /cmd_vel reports two publishers and #35's
        # single-final-publisher rule is violated.
        Node(
            package='opennav_docking',
            executable='opennav_docking',
            name='docking_server',
            output='screen',
            parameters=[nav2_params, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', 'cmd_vel_dock')],
            condition=IfCondition(launch_docking_server),
        ),

        # opennav_docking is a lifecycle node: without a manager it stays
        # unconfigured and its action servers never become available.
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_docking',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['docking_server'],
            }],
            condition=IfCondition(launch_docking_server),
        ),
    ])
