# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.actions import OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, SetParameter
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('openamrobot_nav2')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    status_profile_file = LaunchConfiguration('status_profile_file')
    log_level = LaunchConfiguration('log_level')
    enabled_producers = LaunchConfiguration('enabled_producers')

    # waypoint_follower is deliberately NOT started (Alex's finding on #90 at
    # 2e0b8f3): follow_waypoints treats a stop-gate-cancelled child
    # NavigateToPose as a failed waypoint, and with stop_on_failure: false
    # (nav2_params.yaml) it just continues to the NEXT waypoint on its own -
    # a new child goal with no fresh operator request, breaking D-14
    # ("Resume clears the inhibit only, never restarts motion"). Disabled
    # for Build 1 rather than gated: _CANCEL_ACTIONS/the goal-authority
    # ledger only track single-goal actions, not a multi-goal sequencer's
    # own internal continuation logic, so gating this properly needs its
    # own design, not a quick addition here. Not starting it at all means
    # no /follow_waypoints server ever exists, so an external client
    # cannot submit that goal in the first place - see
    # test_navigation_launch_no_waypoint_follower.py.
    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'smoother_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
        'collision_monitor',
    ]

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    #
    # default_nav_to_pose_bt_xml/default_nav_through_poses_bt_xml (D-19 audit,
    # platform-sw#124, folded with #164 23 Nov 2026): the YAML can only hold a
    # relative placeholder string - nav2_bt_navigator needs an absolute path,
    # so it's resolved here, same pattern as autostart above. See the BT
    # files' own comments for why BackUp is removed from both.
    param_substitutions = {
        'autostart': autostart,
        'default_nav_to_pose_bt_xml': os.path.join(
            bringup_dir, 'behavior_trees', 'navigate_to_pose.xml'),
        'default_nav_through_poses_bt_xml': os.path.join(
            bringup_dir, 'behavior_trees', 'navigate_through_poses.xml'),
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1'
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack',
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Use composed bringup if True',
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name',
        default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition',
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.',
    )

    declare_status_profile_file_cmd = DeclareLaunchArgument(
        'status_profile_file',
        default_value=os.path.join(bringup_dir, 'config', 'navigation_status_profile.yaml'),
        description='Full path to the navigation_status_node profile YAML',
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info', description='log level'
    )

    declare_enabled_producers_cmd = DeclareLaunchArgument(
        'enabled_producers',
        default_value='navigate_to_pose,navigate_through_poses,dock_robot,undock_robot',
        description=(
            'Comma-separated subset of navigate_to_pose, navigate_through_poses, '
            'dock_robot, undock_robot: the producers safety_stop_gate_node treats as '
            'enabled for release condition (a) (platform-sw#124, D-13). A producer '
            'left out is excluded by name, never inferred from an absence of traffic.'
        ),
    )

    load_nodes = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            # NOTE: the scan body filter is NOT launched here. Filtering is a DATA-SOURCE
            # responsibility (Raj review PR1): both the sim profile (sim_bringup_launch.py)
            # and the real profile start openamrobot_perception/scan_body_filter (issue #74:
            # sim switched off the laser_filters truncation chain, which couldn't mask an
            # interior sector - see scan_body_filter_sim.yaml). This launch only CONSUMES
            # /scan_filtered, guaranteeing exactly one publisher per profile.
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # Reactive-safety chain: controller -> cmd_vel_nav -> velocity_smoother
                # -> cmd_vel_smoothed -> collision_monitor -> cmd_vel (final, to the base).
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # Recovery/teleop behaviors (spin, backup, drive_on_heading,
                # assisted_teleop) must go through the same reactive-safety chain
                # as the controller (#35, GATE-A): without this remap they publish
                # straight to the final /cmd_vel, bypassing velocity_smoother AND
                # collision_monitor entirely.
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # goal_pose is remapped to goal_pose_bt_navigator_unused - a name
                # NOTHING publishes to, in either profile (platform-sw#90/#124,
                # Alex's 14 Nov review, following Nikolai's 14 Nov Gazebo
                # reproduction): bt_navigator's own internal self_client_ bypasses
                # navigate_to_pose_goal_proxy_node.py entirely for any goal that
                # reaches it this way, which is exactly the defect Nikolai's
                # reproduction confirmed (the public navigate_to_pose action's own
                # status/cancel saw nothing for a UI goal sent this path). The
                # nav-only profile's forwarder (goal_pose_forwarder_node.py) now
                # sends every /goal_pose as a real NavigateToPose goal on the
                # PUBLIC navigate_to_pose name instead, through the proxy like any
                # other client. This DOES orphan the docking node's own forward
                # target (dock_trigger.py still publishes to goal_pose_nav, which
                # now has no subscriber) - deliberately out of scope here per
                # Alex's review ("the docking helper's /goal_pose path is not part
                # of this PR"), harmless today since Build 1 ships use_docking:=
                # false, and left for #124's own dock proxy to give docking the
                # same proxy-based path. navigate_to_pose and navigate_through_
                # poses are each remapped to their own _real name so navigate_to_
                # pose_goal_proxy_node.py/navigate_through_poses_goal_proxy_node.py
                # can claim the public names instead (platform-sw#124, D-13: "one
                # platform node that owns the goal handles") - every sender that
                # calls those two names directly (not through goal_pose) keeps
                # calling the same name and is transparently redirected through
                # the proxy, no change needed there.
                remappings=remappings + [
                    ('goal_pose', 'goal_pose_bt_navigator_unused'),
                    ('navigate_to_pose', 'navigate_to_pose_real'),
                    ('navigate_through_poses', 'navigate_through_poses_real'),
                ],
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # #35/#90: input is cmd_vel_gated, not twist_mux's raw cmd_vel_mux
                # output directly - every cmd_vel source (nav/dock/manual/stop) has
                # to clear the mux AND safety_stop_gate_node's post-mux lock check
                # first (platform-sw#90, Alex's review: a nonzero Twist from some
                # OTHER publisher on cmd_vel_stop would otherwise clear the mux at
                # equal priority and reach here unmodified - see that node's own
                # docstring). Output stays cmd_vel_smoothed.
                remappings=remappings + [('cmd_vel', 'cmd_vel_gated')],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # cmd_vel_in_topic=cmd_vel_smoothed, cmd_vel_out_topic=cmd_vel
                # (set in nav2_params.yaml).
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[
                    {'autostart': autostart},
                    {'node_names': lifecycle_nodes},
                    {'bond_timeout': 60.0},
                ],
            ),
        ],
    )

    # Plain Python node, not a LifecycleNode and not composable (no C++
    # component to register), so it runs unconditionally here rather than
    # inside either GroupAction above - the same process either way,
    # regardless of use_composition. It only watches the nodes those
    # GroupActions start; it has no configure/activate services of its own,
    # so it is deliberately not in lifecycle_nodes.
    status_node = Node(
        package='openamrobot_nav2',
        executable='navigation_status_node',
        name='navigation_status_node',
        output='screen',
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[{'use_sim_time': use_sim_time, 'profile_path': status_profile_file}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # Plain Python nodes, not composable, so they run unconditionally here
    # too, regardless of use_composition - same reasoning as status_node
    # above. Each owns every goal handle for its own action (platform-sw#124,
    # D-13): bt_navigator's own navigate_to_pose/navigate_through_poses are
    # each remapped to their own _real name in both GroupActions above, and
    # these nodes claim the public names instead, relaying every goal end to
    # end and reporting sent/done to the goal-authority ledger via
    # goal_authority_events - see each node's own module docstring.
    navigate_to_pose_goal_proxy_node = Node(
        package='openamrobot_nav2',
        executable='navigate_to_pose_goal_proxy_node',
        name='navigate_to_pose_goal_proxy',
        output='screen',
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # Same reasoning as navigate_to_pose_goal_proxy_node above - bt_navigator's
    # own navigate_through_poses is remapped to navigate_through_poses_real in
    # both GroupActions above, and this node claims the public name instead.
    navigate_through_poses_goal_proxy_node = Node(
        package='openamrobot_nav2',
        executable='navigate_through_poses_goal_proxy_node',
        name='navigate_through_poses_goal_proxy',
        output='screen',
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # #35/#90 command arbitration chain: every cmd_vel source -> twist_mux ->
    # cmd_vel_mux -> safety_stop_gate_node (post-mux lock check) -> cmd_vel_gated
    # -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> cmd_vel
    # (final). twist_mux is not a composable component, so - like status_node
    # above - these three run as plain nodes unconditionally, outside either
    # GroupAction, regardless of use_composition. None are nav2-lifecycle-managed,
    # so none are in lifecycle_nodes. Config: config/twist_mux.yaml (posted on
    # issue #35).
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[os.path.join(bringup_dir, 'config', 'twist_mux.yaml'),
                    {'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings + [('cmd_vel_out', 'cmd_vel_mux')],
    )

    # Owns /safety/stop_lock + /safety/stop_lock_release + /safety/stop_lock_engage,
    # and publishes the zero Twist on cmd_vel_stop while locked - twist_mux never
    # does this itself (see safety_stop_gate_node.py). Starts locked by default.
    #
    # enabled_producers is declared as a comma-separated string (launch arguments
    # are string substitutions) and resolved to a real list here via
    # OpaqueFunction, at launch time, into the enabled_producers parameter
    # safety_stop_gate_node actually declares (platform-sw#124, D-13).
    def _make_safety_stop_gate_node(context, *args, **kwargs):
        producers = [
            p.strip() for p in context.perform_substitution(enabled_producers).split(',')
            if p.strip()
        ]
        return [Node(
            package='openamrobot_nav2',
            executable='safety_stop_gate_node',
            name='safety_stop_gate_node',
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[{'use_sim_time': use_sim_time, 'enabled_producers': producers}],
            arguments=['--ros-args', '--log-level', log_level],
        )]

    safety_stop_gate_node = OpaqueFunction(function=_make_safety_stop_gate_node)

    # Relays /ui/cmd_vel (TwistStamped) down to plain Twist on cmd_vel_joy, dropping
    # anything older than 0.25s off header.stamp - twist_mux's use_stamped is false
    # globally (see twist_mux.yaml), so this is the only place stamping is handled.
    ui_cmd_vel_relay_node = Node(
        package='openamrobot_nav2',
        executable='ui_cmd_vel_relay_node',
        name='ui_cmd_vel_relay_node',
        output='screen',
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--ros-args', '--log-level', log_level],
    )

    # #90 (Mohamed's review): twist_mux's lock defaults fail-closed on its own
    # now (twist_mux.yaml timeout: 0.3), but that default only trips once
    # now() has advanced past 0.3s of whatever clock the mux uses - with
    # use_sim_time true and a sim clock that starts near zero, a cold-boot
    # mux could briefly read unlocked before either that threshold or a real
    # lock sample from safety_stop_gate_node arrives. ui_cmd_vel_relay_node
    # is the only unmanaged, non-lifecycle Twist producer in this file (the
    # nav/docking producers are lifecycle-managed and don't publish until
    # explicitly activated, well after this window) - delaying it on the
    # launch orchestrator's own wall clock, independent of use_sim_time,
    # guarantees twist_mux and safety_stop_gate_node have been running long
    # enough (comfortably more than one 0.1s tick and, in practice, any sim
    # clock already advancing from a real wall-clock delay) before this raw
    # producer can emit anything. This is a complement to the timeout fix,
    # not a replacement for it - it only covers the one unmanaged producer
    # that can run this early; it does not by itself make twist_mux
    # fail-closed.
    delayed_ui_cmd_vel_relay_node = TimerAction(
        period=1.0,
        actions=[ui_cmd_vel_relay_node],
    )

    load_composable_nodes = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=[
                    ComposableNode(
                        package='nav2_controller',
                        plugin='nav2_controller::ControllerServer',
                        name='controller_server',
                        parameters=[configured_params],
                        # Reactive-safety chain (see non-composed controller above).
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_smoother',
                        plugin='nav2_smoother::SmootherServer',
                        name='smoother_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_planner',
                        plugin='nav2_planner::PlannerServer',
                        name='planner_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_behaviors',
                        plugin='behavior_server::BehaviorServer',
                        name='behavior_server',
                        parameters=[configured_params],
                        # See the non-composed behavior_server above (#35, GATE-A).
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_bt_navigator',
                        plugin='nav2_bt_navigator::BtNavigator',
                        name='bt_navigator',
                        parameters=[configured_params],
                        # See the non-composed bt_navigator above: goal_pose
                        # remapped to a name nothing publishes to (platform-sw#90,
                        # Alex's 14 Nov review), navigate_to_pose/
                        # navigate_through_poses through their own goal_proxy_node.
                        remappings=remappings + [
                            ('goal_pose', 'goal_pose_bt_navigator_unused'),
                            ('navigate_to_pose', 'navigate_to_pose_real'),
                            ('navigate_through_poses', 'navigate_through_poses_real'),
                        ],
                    ),
                    ComposableNode(
                        package='nav2_velocity_smoother',
                        plugin='nav2_velocity_smoother::VelocitySmoother',
                        name='velocity_smoother',
                        parameters=[configured_params],
                        # #35/#90: see the non-composed velocity_smoother above -
                        # input is cmd_vel_gated (post-mux, post-lock-check), not
                        # cmd_vel_mux or the raw controller topic.
                        remappings=remappings + [('cmd_vel', 'cmd_vel_gated')],
                    ),
                    ComposableNode(
                        package='nav2_collision_monitor',
                        plugin='nav2_collision_monitor::CollisionMonitor',
                        name='collision_monitor',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_lifecycle_manager',
                        plugin='nav2_lifecycle_manager::LifecycleManager',
                        name='lifecycle_manager_navigation',
                        parameters=[
                            {
                                'autostart': autostart,
                                'node_names': lifecycle_nodes,
                                'bond_timeout': 60.0,
                            }
                        ],
                    ),
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_status_profile_file_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_enabled_producers_cmd)
    # Add the actions to launch all of the navigation nodes
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)
    ld.add_action(status_node)
    ld.add_action(navigate_to_pose_goal_proxy_node)
    ld.add_action(navigate_through_poses_goal_proxy_node)
    ld.add_action(twist_mux_node)
    ld.add_action(safety_stop_gate_node)
    ld.add_action(delayed_ui_cmd_vel_relay_node)

    return ld
