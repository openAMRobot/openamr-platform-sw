"""
Top-level OpenAMRobot bring-up — pick simulation or real with ``sim:=``.

ONE command brings up the WHOLE stack (data source + localization + navigation),
for both profiles. The same Nav2 stack and the SAME ``nav2_params.yaml`` run in both
cases; only the data source and the clock differ.

* ``sim:=false`` (default) — real hardware: openamrobot_drivers + openamrobot_perception
  + EKF + measured static TFs, then localization + Nav2 with ``use_sim_time:=false`` and
  ``goal_pose_forwarder_node`` (so the RViz "2D Goal Pose" reaches Nav2 through the public
  navigate_to_pose action, platform-sw#90). No Gazebo window; RViz only if ``use_rviz:=true``.
  Needs the real hardware and a real map.
* ``sim:=true`` — simulation: openamrobot_gazebo (Gazebo + gz_bridge + robot_state_publisher)
  publishes the same topics, then localization + Nav2 with ``use_sim_time:=true``; docking is
  OFF by default here too (see D-19 below — #124's dock_robot server does not exist yet, on
  either profile). Opens the Gazebo window; no hardware needed. This makes
  ``sim:=true`` the single command for the whole simulation (it replaces the legacy
  ``openamrobot_docking/bringup_sim.launch.py``, which still works for backwards compatibility).

Docking is OFF by default on BOTH profiles (D-19, Alex's 19 Nov owner decision, superseding the
11 Nov sim-on/real-off split once the goal-proxy question was settled — #124's dock_robot server
does not exist yet, so there is nothing for either profile to start). ``goal_pose_forwarder_node``
is therefore the sole ``/goal_pose`` forwarder by default in both profiles, sending every pose as
a real NavigateToPose goal on the public navigate_to_pose action (platform-sw#90). Pass
``use_docking:=true`` explicitly to opt into testing #124 once the dock_robot server lands on
that branch — it is not a supported configuration otherwise, and remains off on the real robot
until D-19's three conditions (see the ``use_docking`` DeclareLaunchArgument below) are also met
there.

  # real, everything
  ros2 launch openamrobot_bringup bringup.launch.py
  # sim, everything + RViz
  ros2 launch openamrobot_bringup bringup.launch.py sim:=true use_rviz:=true
  # real, your map
  ros2 launch openamrobot_bringup bringup.launch.py map:=/path/to/real_map.yaml
  # real, lighter (no camera)
  ros2 launch openamrobot_bringup bringup.launch.py sim:=false use_camera:=false

For step-by-step / per-terminal launching (debugging), see openamrobot_bringup/README.md
"Individual commands"; each include below can be launched on its own.

The map is injected by writing a temporary copy of ``nav2_params.yaml`` with ``map_server``'s
``yaml_filename`` already set, then launching localization with ``map:=''`` (its simple,
no-condition path). This is deterministic — the stock ``localization_launch.py`` map-argument
mechanism (RewrittenYaml + ``map==''`` conditions) does not propagate reliably through an
include, leaving ``map_server`` with an empty ``yaml_filename`` and stalling the lifecycle.
"""
import atexit
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _truthy(value):
    return str(value).lower() in ('true', '1', 'yes')


ROBOT_PROFILES = ('2.0', 'lab')


def _apply_overlay(base, overlay, path=''):
    """Set the overlay's leaf values in base. A key base does not have is an error."""
    for key, value in (overlay or {}).items():
        where = f'{path}.{key}' if path else str(key)
        if key not in base:
            raise RuntimeError(f'robot profile sets {where}, which nav2_params.yaml does not have')
        if isinstance(value, dict) and isinstance(base[key], dict):
            _apply_overlay(base[key], value, where)
        else:
            base[key] = value


def _params_with_map(nav2_share, map_file, is_sim, robot_profile='2.0'):
    """
    Write a temp copy of nav2_params.yaml with map_server.yaml_filename = map_file.

    Returns the temp file path. Lets localization run its simple (no map-condition) node
    while map_server still gets the map — deterministic across includes.

    robot_profile other than 2.0 applies config/profiles/<profile>.yaml on top (#237).
    """
    src_yaml = os.path.join(nav2_share, 'config', 'nav2_params.yaml')
    with open(src_yaml) as f:
        data = yaml.safe_load(f)
    if robot_profile not in ROBOT_PROFILES:
        raise RuntimeError(
            f'unknown robot_profile {robot_profile!r}, expected one of {ROBOT_PROFILES}')
    if robot_profile != '2.0':
        with open(os.path.join(nav2_share, 'config', 'profiles', robot_profile + '.yaml')) as f:
            _apply_overlay(data, yaml.safe_load(f))
    data.setdefault('map_server', {}).setdefault('ros__parameters', {})['yaml_filename'] = map_file
    if not is_sim:
        # The real robot is almost never at the map origin at startup. nav2_params.yaml has
        # set_initial_pose:true at (0,0) — correct for sim (robot spawns at origin), but it
        # mislocalizes the real robot. Disable it so the operator sets the pose with RViz
        # "2D Pose Estimate" (matches the old bringall.sh auto-pose step).
        data.setdefault('amcl', {}).setdefault('ros__parameters', {})['set_initial_pose'] = False
    fd, path = tempfile.mkstemp(prefix='nav2_params_map_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)
    # Don't leak the temp file: remove it when the launch process exits (the nodes have read
    # their parameters by then). Avoids accumulating /tmp/nav2_params_map_* on the Pi.
    atexit.register(lambda p=path: os.path.exists(p) and os.remove(p))
    return path


def launch_setup(context, *args, **kwargs):
    nav2 = get_package_share_directory('openamrobot_nav2')
    bringup = get_package_share_directory('openamrobot_bringup')

    sim = LaunchConfiguration('sim').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    gui = LaunchConfiguration('gui').perform(context)
    use_camera = LaunchConfiguration('use_camera').perform(context)
    use_docking = LaunchConfiguration('use_docking').perform(context)
    map_file = LaunchConfiguration('map').perform(context)
    robot_profile = context.launch_configurations.get('robot_profile', '2.0')
    is_sim = _truthy(sim)

    # D-19 (Alex, 19 Nov owner decision on platform-sw#90's item 1, superseding the
    # 11 Nov sim-on/real-off split): docking is OFF by default on BOTH profiles now -
    # #124's dock_robot server does not exist on main, so there is nothing for the
    # simulation default to start either. Resolved here rather than in the
    # declaration so that an explicit use_docking:=true still works once #124 lands
    # (sim, to test it) or D-19's three real-profile conditions are met (real).
    if use_docking == '':
        use_docking = 'false'
        print('[bringup] D-19 (19 Nov): docking is off by default on both profiles '
              '(pass use_docking:=true only once #124 conditions are met)')
    # platform-sw#125 supplies that server (docking_action_servers.sh): the opt-in above now
    # has something to start, while the default stays OFF exactly as D-19 requires.

    # Map gating (Raj review PR2): the real robot must NOT silently fall back to the bundled
    # sim map.
    if not map_file:
        if is_sim:
            map_file = os.path.join(nav2, 'maps', 'my_map.yaml')   # sim: the walled_world map
        else:
            raise RuntimeError(
                'sim:=false requires an explicit map: pass map:=/path/to/your_real_map.yaml '
                '(the bundled sim map is never used on the real robot).')
    if not os.path.exists(map_file):
        raise RuntimeError('map file not found: ' + map_file)

    def src(pkg, rel):
        return PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', rel))

    actions = []

    # --- data source: ONE of the two ---
    if is_sim:
        gazebo = get_package_share_directory('openamrobot_gazebo')
        actions.append(IncludeLaunchDescription(
            src(gazebo, 'gz_simulator.launch.py'),
            launch_arguments={
                'gui': gui,
                'legacy_camera': 'true' if _truthy(use_docking) else 'false',
            }.items()))
        # Scan filtering is a DATA-SOURCE responsibility (Raj review PR1): the SIM profile owns its
        # filter here (the REAL profile owns it via openamrobot_perception). This keeps exactly
        # ONE /scan_filtered publisher per profile; navigation_launch only consumes it.
        #
        # issue #74 / PR #97: this used to run laser_filters::scan_to_scan_filter_chain against
        # openamrobot_nav2/config/scan_body_filter.yaml - a pure truncation filter that could only
        # keep one contiguous angular window, and that file was deleted in #97 (it couldn't mask
        # an interior sector while keeping both wraparound ends, which is what the post-mount-
        # rotation body footprint needs - see scan_body_filter_sim.yaml). #97 switched the OTHER
        # sim entry point (openamrobot_nav2/sim_bringup_launch.py) to the per-sector masking node,
        # but missed this one, leaving this launch pointed at the now-deleted file. Matching that
        # fix here: same node, same sim-specific config.
        actions.append(Node(
            package='openamrobot_perception', executable='scan_body_filter',
            name='scan_body_filter',
            parameters=[os.path.join(nav2, 'config', 'scan_body_filter_sim.yaml'),
                        {'use_sim_time': True}]))
        # Goal routing (sim) — SYMMETRIC to the real branch below, gated by use_docking.
        # navigation_launch remaps bt_navigator's goal to a name nothing publishes to
        # (platform-sw#90), so the RViz "2D Goal Pose" (/goal_pose) must be forwarded onto
        # the public navigate_to_pose action or it never reaches Nav2. Exactly ONE forwarder
        # runs: dock_trigger (when docking) OR goal_pose_forwarder_node (nav-only) — never both.
        if _truthy(use_docking):
            # Sim docking layer (gz camera_info bridge + sync + apriltag_sim + detected_dock_pose +
            # dock_trigger). dock_trigger OWNS /goal_pose and forwards it to /goal_pose_nav - which
            # bt_navigator no longer listens on (#124's own scope to fix, not this PR's). This
            # folds the legacy openamrobot_docking/bringup_sim.launch.py into the unified bringup:
            # `sim:=true` now does Gazebo + Nav2 + docking in one command.
            docking = get_package_share_directory('openamrobot_docking')
            actions.append(IncludeLaunchDescription(
                src(docking, 'openamrobot_docking.launch.py'),
                launch_arguments={'use_sim_time': sim}.items()))
        else:
            # nav-only debug (no docking): the standalone forwarder (same brick you'd launch
            # by hand in the per-terminal workflow). Exactly one forwarder -> here
            # goal_pose_forwarder_node, no docking.
            actions.append(IncludeLaunchDescription(src(bringup, 'goal_relay.launch.py')))
    else:
        actions.append(IncludeLaunchDescription(
            src(bringup, 'real_bringup.launch.py'),
            launch_arguments={'use_camera': use_camera,
                              'imu_topic': LaunchConfiguration('imu_topic')}.items()))
        # Goal routing (real only). navigation_launch remaps bt_navigator's goal to a name
        # nothing publishes to (platform-sw#90) - the docking node's own gate on /goal_pose
        # (undock-before-navigate) stays unchanged, out of this PR's scope (#124).
        if _truthy(use_docking):
            # Real docking: dock_trigger OWNS /goal_pose and forwards it to /goal_pose_nav (after
            # undocking if docked, immediately otherwise) - bt_navigator no longer listens on that
            # name (#124's own scope), same as the sim branch above. Needs the physical dock and
            # tags (config/tags_36h11.yaml, config/dock_trigger.yaml). Harmless if the dock is
            # absent (just forwards goals nowhere useful yet).
            docking = get_package_share_directory('openamrobot_docking')
            actions.append(IncludeLaunchDescription(
                src(docking, 'docking_real.launch.py'),
                launch_arguments={'use_sim_time': sim}.items()))
        else:
            # nav-only debug (no docking): the standalone forwarder (same brick you'd launch
            # by hand in the per-terminal workflow). Exactly one forwarder -> here
            # goal_pose_forwarder_node, no docking.
            actions.append(IncludeLaunchDescription(src(bringup, 'goal_relay.launch.py')))

    # --- same Nav2 stack on top of either source ---
    # map injected via a temp params file (see module docstring); localization runs map:=''.
    params_with_map = _params_with_map(nav2, map_file, is_sim, robot_profile)
    actions.append(IncludeLaunchDescription(
        src(nav2, 'localization_launch.py'),
        launch_arguments={
            'map': '', 'params_file': params_with_map, 'use_sim_time': sim,
        }.items()))
    # enabled_producers (platform-sw#124, D-13; panthera-momagdii's #90 review, P1): derived
    # from THIS profile's own use_docking, not left at navigation_launch.py's own default
    # (which enables all four unconditionally). With use_docking:=false no docking server/
    # heartbeat exists at all, so dock_robot/undock_robot must be excluded by name here, or
    # _release_blockers() reads them as never-received/UNKNOWN forever and Resume never
    # succeeds in nav-only mode.
    enabled_producers = (
        'navigate_to_pose,navigate_through_poses,dock_robot,undock_robot' if _truthy(use_docking)
        else 'navigate_to_pose,navigate_through_poses')
    actions.append(IncludeLaunchDescription(
        src(nav2, 'navigation_launch.py'),
        # navigation_launch no longer runs a scan filter (it's owned by the data source above) —
        # it only consumes /scan_filtered. Exactly one /scan_filtered publisher per profile.
        # Same params file as localization, so a robot profile reaches the controller,
        # the smoother, the costmaps and the collision monitor as well (#237).
        launch_arguments={'use_sim_time': sim, 'enabled_producers': enabled_producers,
                          'params_file': params_with_map}.items()))
    actions.append(IncludeLaunchDescription(
        src(nav2, 'map_saver_launch.py'),
        launch_arguments={'use_sim_time': sim}.items()))

    if _truthy(use_rviz):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_view.rviz')],
            parameters=[{'use_sim_time': is_sim}]))

    return actions


def generate_launch_description():
    # Fails early if openamrobot_nav2 is not installed (launch_setup resolves it again).
    get_package_share_directory('openamrobot_nav2')
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='true = Gazebo simulation; false = real hardware.'),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Open RViz with the Nav2 view.'),
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='Sim only: open the Gazebo 3D window (false = headless).'),
        DeclareLaunchArgument(
            'use_camera', default_value='true',
            description='Real only: launch the IMX708 camera (false = lighter load).'),
        DeclareLaunchArgument(
            'imu_topic', default_value='/imu/data_raw', choices=['/imu/data_raw', '/imu/data'],
            description=('Real only: IMU topic the EKF reads. /imu/data_raw = 2.0 base firmware '
                         '(D-10); /imu/data = Gate A Teensy.')),
        DeclareLaunchArgument(
            'robot_profile', default_value='2.0', choices=list(ROBOT_PROFILES),
            description=('Nav2 parameter profile. 2.0 = nav2_params.yaml as it is; lab = the '
                         'Release 1 lab robot, config/profiles/lab.yaml applied on top (#237).')),
        DeclareLaunchArgument(
            'use_docking', default_value='',
            description='Empty (default) means OFF on BOTH profiles (D-19, Alex, 19 Nov owner '
                        "decision on #90's item 1 - #124's dock_robot server does not exist "
                        'on main yet, so the simulation default has nothing to start either). '
                        'D-19 (Alex, 11 Nov) separately keeps reverse and automatic undock '
                        'disabled in Build 1, and the opennav_docking server exposes a direct '
                        '/undock_robot that the #90 constant cannot gate, so the real profile '
                        'must not start it until (1) release no longer needs a dock_robot '
                        'server, (2) a direct /undock_robot produces no motion, and (3) the '
                        'real-profile runtime test runs - those three stay the real-robot bar '
                        'even once #124 lands for simulation. Dock_trigger owns /goal_pose and '
                        'IS the goal forwarder when on; when off (the default) '
                        'goal_pose_forwarder_node takes over, sending every /goal_pose as a '
                        'real NavigateToPose goal on the public navigate_to_pose action '
                        '(platform-sw#90). Exactly one forwarder runs in either case.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Map YAML for AMCL/localization. Empty -> sim uses the bundled '
                        'walled_world map; sim:=false REQUIRES an explicit map:= (no silent '
                        'bundled-map fallback).'),
        OpaqueFunction(function=launch_setup),
    ])
