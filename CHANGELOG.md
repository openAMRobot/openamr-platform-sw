# Changelog

All notable changes to this repository should be documented in this file.

This project follows a simple changelog structure:

- `Added` for new features
- `Changed` for changes in existing functionality
- `Fixed` for bug fixes
- `Documentation` for documentation updates
- `Simulation` for simulation-related changes
- `Maintenance` for repository structure, CI, metadata, and contribution process

## Unreleased

### Maintenance: pinned Gazebo builds come from the Jazzy snapshot (23 Dec 2026, #267)

- `station-alignment-tests`, `clearance-trials` and `description-tests` install the pinned Gazebo vendor
  builds from the Jazzy snapshot of 16 Nov 2026. A ROS sync removed them from packages.ros.org and the
  three workflows failed at install. The builds and the version check are unchanged
  (gz-sim 8.15.0, sdformat 14.9.0).

### Fixed: a planner failure stops the base before recovery (18 Dec 2026, #251)

- `navigate_to_pose.xml`, `navigate_through_poses.xml`: the planner no longer has its own wait and costmap
  clear. A planner failure now fails the pipeline at once, which halts `FollowPath`. Before, the base kept
  driving for the 2 s wait on the path the planner had just rejected (bench 15 Dec, C4).
- Recovery itself is unchanged: clears, Spin and Wait still run from the outer recovery, after the halt.
  Each planner failure now uses one of the six recovery attempts, so a blocked goal fails sooner.
- New `test_behavior_trees_planner_failure_halts_path.py` (3 tests), added to `nav-status-tests`.
- Not in this change: paths through an obstacle after a costmap clear (same issue, next PR), and stage 1 of
  `navigate_to_station.xml`.

### Added: EKF test on inputs at the firmware rate (20 Dec 2026, PB-NAV-06)

- New `openamrobot_bringup/test/test_ekf_firmware_rate_inputs.py` (3 tests): the real `ekf_node` with
  `ekf.yaml`, wheel odometry and IMU replayed at 50 Hz. The EKF publishes at 27 Hz or more, follows the
  speed and the yaw rate, and reports a stop within 0.2 s. It runs on its own ROS domain, on the local
  machine only.
- `drivers-bringup-tests` installs `robot_localization` and runs it in its own step. Test only; no value changed.

### Simulation: SIL effective track 0.411 m on main (13 Dec 2026, #240)

- `openamrobot_sil/config/sil.yaml`: `wheel_separation` 0.400 -> 0.411 m, the effective track of the
  simulated plant. Same change as rc.1 (`4948644`), which was not on main. Calibration of the twin
  only: the model and the DiffDrive plug-in keep 0.400 m, and it is not a measurement of the real base.
- `test_sil_config.py`: one new test; `sil-tests` protocol count 228 -> 229.

### Changed — Nav2: collision_monitor stop zone per D-16, three sub-polygons, min_points 2 (6 Dec 2026, Proposed, #113, #35)

- `FootprintStop` velocity polygon added to `collision_monitor`: sub-polygons `forward`, `rotation`, `stopped`
  (catch-all, last) at full footprint width, `min_points: 2` (was 6 on the single `forward`-only pre-D-16 shape),
  `source_timeout: 0.5` (was 1.0). Decided by Alex 8 Nov 2026 (P-03 rev20.6 item 30 A2), closing the gap Mohamed found
  on #35: Nav2's VelocityPolygon keeps the previously matched sub-polygon when none matches, so a single `forward`
  shape could stay selected through a rotate or reverse command. `test_collision_monitor_stop_zone_config.py` checks
  the stop zone exists, is fixed geometry in `base_link`, applies at the configured forward speed, the effective
  minimum range (max of the LiDAR's own minimum and the monitor's `scan.min_range`) is inside it across the
  footprint width, `min_points` is reachable by a 0.05 m obstacle at the worst-case (side) probe, and `min_points` is
  exactly the approved value 2 (12 Dec 2026: was "below 6", which a change to 3 would have passed). Not a
  reachability claim: since #156/#204, 6 returns would be reachable too. The test also checks that the rotation and
  stopped shapes are the costmap footprint polygon without Nav2's `footprint_padding` (#223).
  Rotation and stopped sub-polygon geometry (exact linear ranges, the already-approved local_costmap footprint used
  as their shape) is this session's own reading of "full footprint width" / "shaped as the robot's own footprint" -
  the decision gave the numbers for `min_points`/`source_timeout`/width, not literal rotation/stopped coordinates -
  not yet confirmed by Mohamed or Alex. Behavioural validation with a real `collision_monitor` (motion transitions,
  missing scan data) is #233. Simulation configuration check only, not safety evidence.
- 14 Dec 2026, from Mohamed's review: `forward.linear_max` 0.25 -> 1.0, the same upper bound as the catch-all.
  Before, a forward command above 0.25 m/s matched `stopped` (the bare footprint, 0.415 m ahead) instead of
  `forward` (0.565 m ahead). The smoother caps at 0.20 m/s today, but the zone no longer relies on that.
  `test_every_forward_speed_selects_the_forward_zone` fails when the bound is put back.

### Fixed — SIL: flaky clock event test in test_reconcile_141.py (10 Dec 2026, #224)

- `test_command_only_drive_comes_back_at_zero_after_a_clock_event` triggered the clock event while
  receive PDOs of the host could still be queued in the drive emulator. A queued target is applied
  after the power cycle (known, #159), so the test read 19 rpm where it expects zero. The test now
  waits until the drive has taken every frame. Test only; the emulator is not changed.

### Simulation: motion limits per command layer (4 Dec 2026, Proposed)

- `docs/architecture/motion_limits.md` and `openamrobot_sil/test/test_motion_limit_layers.py`:
  speed and deceleration of Nav2, the smoother, docking, Gazebo DiffDrive and the ZLAC8015D
  emulator against SPEED-CEILING and MASS-LEDGER D-29. Seven breaches declared against #172; no
  parameter changed. Rebuilt from the stale draft #173 (19 Nov 2026 base): the wheel radius
  moved 0.100->0.098 m in the gap (Alex, 15 Nov 2026), which moves the ZLAC8015D emulator's
  declared figures; the test now derives them from one wheel-radius read instead of a literal.

### Changed — EKF reads /imu/data_raw directly (4 Dec 2026, Proposed, D-10, RC2-D02)

- `ekf.yaml`'s `imu0` moves from `/imu/data` to `/imu/data_raw` (OpenAMRobot 2.0 base
  firmware; no host IMU filter). A new `imu_topic` launch argument on `bringup.launch.py`,
  `bringup_composed.launch.py` and `real_bringup.launch.py` keeps `/imu/data` selectable
  for a Gate A (legacy Teensy) run. Rebuilt from the stale draft #129.

### Fixed — Nav2: operator cancel no longer reports ABORTED (4 Dec 2026, #189)

- `navigate_to_pose_goal_proxy_node.py` and `navigate_through_poses_goal_proxy_node.py` reported the public goal as
  ABORTED, not CANCELED, whenever the real goal ended in any terminal status other than CANCELED or SUCCEEDED while the
  public wrapper's own cancel had already been requested and accepted - reported during #90 review (Alex's P2 item 3).
  In production this is exactly what happens when `safety_stop_gate_node.py`'s own `_cancel_all_goals()` fires the
  real-server cancel and the public-proxy cancel as two independent, unordered IPC calls and Nav2 reports ABORTED on
  the real goal. Both proxies now check `goal_handle.is_cancel_requested` in that branch and report CANCELED, matching
  the existing STATUS_CANCELED branch's own handling.

### Fixed — SIL: vcan guard checks the device, setup script sets the CAN frame size (15 Nov 2026)

- `openamrobot_sil` accepted any interface whose name started with `vcan`. It now also requires the device to be under
  `/sys/devices/virtual/net/` and the link type to be CAN, in `canbus.py` and in `scripts/sil_vcan.sh`. A hardware adapter
  renamed to `vcan_drive` is refused (review note on #139). `sil_vcan.sh` sets the MTU explicitly: 16 for classic CAN,
  72 for `IFACE:fd`. The `sil-tests` workflow creates its test bus through the script.

### Simulation — Clock discontinuity gate tests (17 Nov 2026)

- Tests for a forward `/clock` jump, duplicate and delayed `/clock`, first-clock startup, clock loss and recovery, frames queued across a reset, and the health callback (its only effect is the simulation-only zero hold of the Gazebo plant, not a second command authority). `ClockCoordinator` reports a forward jump above 1 s simulation time (proposal, report only); the host stand-in sends nothing before the first `/clock`. No emulator decision logic and no timeout or permit value changed. Gaps found are tracked as strict xfails: #159, #160.

### Simulation — Clock contract implemented for the base and lift SIL (17 Nov 2026)

- One fed `/clock` clock per SIL process (`ClockCoordinator`, `NodeClock`): a stall longer than 1 s wall time (proposal) is reported as "simulation stalled" on a steady health timer, never as a device fault. CTL-017 runs every timer on Gazebo time through the vendored `_now_ms()` hook (no vendored change, no timeout value changed); a time reset is a power cycle and a stall drops motion and the permit. ZLAC8015D wheel feedback and the host stand-in (pacing, keep-alive, heartbeat, permit, BMS timeout) use the fed clock; node timers run on ROS time. Gate tests for pause, reset, restart, delayed frames and runner speed. ZLAC8015D and `canopen_common` still read host time until openamr-platform-fw #57.

### Documentation

- Clock contract for the base and lift SIL (D2, Proposed): `docs/architecture/sil-topology.md` section 6 with domains, rules C1 to C6 and the pause, reset and restart gates; `openamrobot_sil/config/clock_inventory.yaml` lists every clock read with its current and target domain; `test_clock_inventory.py` keeps source and inventory in step. No timer changed.
### Simulation — Firmware in the loop for telemetry: platform-fw image in Renode on the drive bus (15 Nov 2026)

- `sil.launch.py` `stm32:=renode` runs the openamr-platform-fw telemetry image (commit fcf81f8, preset RenodeTest) in
  Renode 1.16.1 with FDCAN1 on `vcan_drive` through Renode's SocketCAN bridge, next to the ZLAC8015D emulator. New
  `stm32:=renode_readonly`: the host test client commands the drive with SIL receive PDOs and sends no SDO frame.
- New nodes `renode_firmware` (banner check, `/sil/fw/console`, `/sil/fw/wheel_speeds`, reset and fresh start) and
  `drive_bus_audit` (candump capture and SDO audit of `vcan_drive`); `scripts/sil_renode_firmware.sh` builds the image.
- Tests: host, Renode-only and Gazebo-integrated (`sil-tests`). Topology section 4.1. Development evidence only.

### Simulation — Base and lift software-in-the-loop on virtual CAN (14 Nov 2026)

- New package `openamrobot_sil`: ZLAC8015D, CTL-017 and Daly BMS emulators on `vcan_drive`, `vcan_aux` and `vcan_bms`, bridged
  to Gazebo Harmonic, a host test client that plays the STM32 CAN role, and `sil.launch.py` (`stm32:=host` or `stm32:=renode`).
  The ZLAC8015D and CTL-017 emulators are the openamr-platform-fw `tools/can_sil` files, vendored unmodified at ad4b023.
  Topology and sources: `docs/architecture/sil-topology.md`. CI: workflow `sil-tests`. Development evidence only.
### Changed (15 Nov 2026; loaded wheel radius)

- Drive wheel collision radius and DiffDrive `wheel_radius` are now the loaded radius 0.098 m (was 0.100). Owner decision 15 Nov 2026: the 200 mm tyre is mounted 2 mm below the castor plane on purpose and compresses about 2 mm under the robot weight, so at rest wheels and castors share one plane and the base is level. With the unloaded 0.100 radius the wheels sat 2 mm inside the floor and a MuJoCo drop test pitched the base 0.59 degrees onto the castors (upperbody-sw #69). The loaded radius is an estimate until the bench measures it.
- New `test_ground_contact.py`: both drive wheels touch the floor plane, the four castor contact spheres are within 0.5 mm of it (0.42 mm today), and the DiffDrive radius equals the collision radius.

### Changed — Robot model: base masses from the roadmap model, every part once (8 Nov 2026)

- Owner decisions of 8 Nov 2026 (P-03 rev20.5 item 29, rev20.6 item 30 A6): every base link with mass reads its inertial from
  `config/roadmap_mass_export.yaml`, a verbatim copy of the openamrobot-docs mass export, pinned by commit and SHA-256 in
  `config/roadmap_mass_export.source.yaml`. Each BOM part is counted once, quantity x datasheet mass (custom parts from
  dimensions and material), on the link where it sits: base_link 49.2 kg (chassis, battery cells, trays, power and compute
  electronics, base camera, rigid parts), the ZLLG80 hub motors on `left_wheel_link` and `right_wheel_link` (3.45 kg each),
  each LPA-VSTH 35K castor on its caster and castor-wheel link (0.3 kg), the RPLIDAR S3 on `lidar_link` (0.115 kg). Base total
  57.4 kg. The legacy `camera_link` is massless (its 0.05 kg was no 2.0 part). The masses were the SolidWorks shell values
  (base_link 4.175 kg, wheels 1.061 kg). `test/test_base_mass.py` checks every link and the expanded total and centre of mass
  against the export (35 description tests). Design values, not weighed.

### Fixed — Robot model: legacy camera_link box no longer drawn on the 2.0 base (1 Nov 2026)

- The legacy Gate A IMX708 `camera_link` placeholder box (0.04 x 0.08 x 0.04 m at xyz
  0.35 0 0.20 from `base_link`) stood above the 2.0 base top cover (top 0.318 m from the
  floor) in RViz and the combined model. Its visual and collision are removed; the link keeps
  its inertial, and `camera_joint`, `camera_optical_frame`, `camera_optical_joint` and the
  Gazebo `/rgb_image` sensor are unchanged. New description test: no base visual or collision
  above z 0.296 m except the lift interface (29 description tests).

### Changed — Robot model: 2.0 sensor frames and simplified collision (#49)

- Sensor links and joints moved to `openamrobot_description/urdf/sensors.xacro`, included by
  `robo_urdf.urdf.xacro`. Poses from the CAD Rev B full assembly (2026-10-15,
  openamr-platform-hw#20) and P-03 rev19.0 item 19; each frame with its source and status in
  `openamrobot_description/config/sensor_frames.yaml`. Existing link and joint names are kept.
- `base_camera_link` (Gemini 336L) at (0.387, 0, 0.046) on the 10° camera mount (was
  (0.376, 0, 0.0445)); `base_tilt` bt05 / bt10 / bt15, default bt10.
- `imu_link` (ICM-42688-P) at the package centre, (0.0544, 0, 0.1210), yaw −π/2 (sensor X → base
  −y, Y → +x) on the electronics bracket (was (0.195, 0, -0.044), and (0.0544, 0, 0.133) rpy 0
  from a measurement against a displaced base plate). The firmware publishes in the sensor frame.
- `us_front_left`, `us_front_right`, `us_rear_left`, `us_rear_right` (4 x MB7060, y ±0.130)
  and `tof_front`, `tof_rear` (2 x TF-Luna, 20° down screening value): x at the sensor faces
  from the CAD; simple visual bodies.
- `lidar_link` unchanged; scan plane 222.05 mm (MMP.07 bracket + 17.5 mm spacer, no standoffs).
  The A1 mesh is replaced with an RPLIDAR S3 cylinder.
- Collision: chassis box, castor boxes and the S3 cylinder instead of the STL meshes; drive and
  castor wheels keep their cylinders and spheres.
- Gazebo IMU sensor on `imu_link` (topic `imu`, 50 Hz) and the `gz-sim-imu-system` plugin (from #69).
- Gazebo: MB7060 and TF-Luna as narrow `gpu_lidar` range sensors on `/ultrasonic/*` and `/tof/*`
  (LaserScan), bridged in `openamrobot_gazebo/config/gz_bridge.yaml`.
- `robot.sdf` frames and the TF tree docs updated.
- Open: `lidar_link` stays at x 0.330 while the CAD places the S3 centre at x 0.321; the CAD
  TF-Luna mount face is 10°, the model uses the 20° screening value.

### Added — Bundle docking (3-tag pipeline)

- **AprilTag 3-tag bundle** at the dock — IDs `0`, `1`, `2` on the family `36h11`, coplanar, all 0.20 m panels (0.16 m black-square edge). Outer tags (id 0, id 2) at `y = ±0.45 m` give a wide 0.90 m baseline for **dock-normal estimation**; centre tag (id 1) at `y = 0` is the docking target.
  - `ros2/src/openamrobot_docking/models/apriltag_dock/model.sdf` — three coplanar visuals, collision widened to `1.10 × 0.20 m` (covers the full bundle).
  - `ros2/src/openamrobot_docking/models/apriltag_dock/materials/textures/apriltag_36h11_id{0,1,2}.png` — three textures (id1 and id2 new).
  - `ros2/src/openamrobot_docking/config/tags_36h11_sim.yaml` — `ids: [0, 1, 2]`, `frames: [charging_dock_tag_0, charging_dock_tag_1, charging_dock_tag_2]`, `size: 0.16` (= 36h11 black-square edge for a 0.20 m panel).
- **Bundle sequencer** in `dock_trigger.py` (~+725 lines):
  - Phase 2: centring scan on the **midpoint of the outer tags** (not a single tag).
  - Phase 3: estimate the dock surface **normal** from the outer tags' wide baseline; back off if arrived too close (`too_close_distance`).
  - Phase 4: drive to a point on the normal (P1 at `predock_distance`), re-verify the normal from there; iterate to P2 at `refined_predock_distance` if disagreement exceeds `normal_tolerance_deg`.
  - Phase 5 (two-regime final approach): FAR — average the 3-tag axis (EMA, depth-weighted) and pure-pursuit it. NEAR (≤ `freeze_axis_distance`) — freeze the axis, run an image-frame visual servo on the centre tag, then a blind straight advance to `docking_distance` (camera→tag depth ≈ 0.15 m).
- **Obstacle guard during drive phases** — LIDAR-cone collision check inside `_drive_to_xy`, `_reverse_distance`, `_goto_point_on_normal`, and `run_undock_sequence`. Pre-check + per-iteration check; wait up to `obstacle_wait_timeout` for the path to clear, then abort. Skipped during Phase 5 (the dock itself is the target). New params: `obstacle_check_enabled`, `obstacle_scan_topic`, `obstacle_forward_distance`, `obstacle_backward_distance`, `obstacle_arc_half_width_deg`, `obstacle_wait_timeout`, `obstacle_check_period`.
- **AMCL kidnap-recovery** — `recovery_alpha_fast: 0.1`, `recovery_alpha_slow: 0.001` in `openamrobot_nav2/config/nav2_params.yaml` (was `0.0` = recovery disabled). Lets the robot relocalise in 1–2 s after Gazebo drag-and-drop / wheel slip / bumps.
- **`camera_info_sync.py`** node in `openamrobot_docking` — stamps `/camera_info` with the image time and republishes as `/camera_info_synced`, so `apriltag_ros`'s exact-sync sees image/info pairs even though Gazebo publishes them at different rates.
- **Debug markers** — green LINE_STRIP (perpendicular line) and red SPHERE (running-average centre) published as `MarkerArray` for RViz, and mirrored inside the Gazebo GUI via the `gz` CLI marker service. Params: `publish_debug_markers`, `debug_marker_topic`, `publish_gz_marker`, `gz_marker_service`, `gz_marker_period`.
- **`13_perception_and_line.md`** + **`14_docking_research.md`** — engineering rationale, validation matrix, failure modes for the bundle pipeline.

### Changed — Bundle migration

- `detected_dock_pose_publisher` `child_frame` default: `charging_dock_apriltag` → `charging_dock_tag_1` (centre tag).
- `dock_trigger.yaml` defaults retuned for the bundle pipeline: `staging_distance: 2.0` (was `2.5`), `docking_distance: 0.15` (was `0.9` — this is now the final **camera→tag depth**, not a map-frame distance), `spin_max_omega: 0.5` (was `0.3` — undock 180° was timing out).
- `package.xml` — `<exec_depend>visualization_msgs</exec_depend>` added for the debug markers.
- Beginner docs realigned with the bundle frame: `docs/architecture/ARCHITECTURE_OVERVIEW.md`, `docs/getting_started/TESTING_GUIDE.md`, `docs/getting_started/TROUBLESHOOTING.md`, and the root `README.md`.
- Package docs realigned with the bundle pipeline: `docs/05_parameters.md` (rewritten), `docs/03_tf_frames.md`, `docs/09_troubleshooting.md`, `docs/10_diagrams.md`, `docs/01_quickstart.md`, `docs/00_overview.md`, `docs/README.md`. The legacy single-tag docs (`02_architecture.md`, `04_apriltag.md`, `06_camera_calibration.md`, `07_reproduce_results.md`, `08_legacy_sequencer.md`) are kept verbatim with a "legacy" banner pointing to docs 13 + 14.

### Added — earlier work (original single-tag pipeline)

- **`openamrobot_docking/docking_sim.launch.py`** — full docking-simulation bringup that composes `openamrobot_gazebo` (Gazebo + bridge), `openamrobot_nav2` (Nav2 + SLAM), and the docking-specific pieces (AprilTag detection, dock_trigger, RViz). Accepts `spawn_x` / `spawn_y` / `spawn_yaw` and auto-projects the world dock pose into the resulting map frame.
- **4-phase docking sequencer** (`ros2/src/openamrobot_docking/scripts/dock_trigger.py`):
  - Phase 1: `NavigateToPose` to a staging zone.
  - Phase 2: open-loop scan until the AprilTag is detected, then closed-loop yaw P-control on the camera-frame angle `atan2(X_optical, Z_optical)` until the tag is centred for N consecutive frames; running-average filter collects M samples.
  - Phase 3: in-place spin to the running-average `perpendicular_yaw`.
  - Phase 4a: pure-pursuit line-tracking — `desired_yaw = perp_yaw − atan2(lateral, line_lookahead_distance)`, `omega = line_yaw_kp · (desired_yaw − robot_yaw)`.
  - Phase 4b: at `distance < visual_servo_distance`, one-shot in-place align spin then straight-line approach to `docking_distance`.
  - Replaces both the discrete reverse-and-realign safety loop and the exponential low-pass auto-calibration with a continuous controller stable around the dock axis.
- **`TagRunningAverage` class** — incremental running mean for the tag position and componentwise sign-aligned quaternion mean. Updates throughout phases 2 and 4.
- **Direct TF helper** `lookup_tag_in_camera_optical` (queries `camera_rgb_optical_frame → charging_dock_apriltag`) so the centring scan is robust to map-frame solvePnP bias.
- **Docking scenario world** `ros2/src/openamrobot_docking/worlds/docking_scenario.sdf` — 10×10 m walled room with the AprilTag dock against the north wall. Robot is spawned at runtime via `ros_gz_sim create`.
- **AprilTag dock model** `ros2/src/openamrobot_docking/models/apriltag_dock/` — 0.40 × 0.40 × 0.01 m static panel textured with `tag0_big.png` (tag36h11 ID 0).
- **`apriltag_sim.launch.yml`** + **`tags_36h11_sim.yaml`** for AprilTag detection from the simulated Gazebo camera (no `camera_ros`, no rectification).
- **`scripts/kill_sim.sh`** — SIGKILLs zombie simulation processes between runs.

### Changed

- **`openamrobot_description/urdf/robo_urdf.urdf.xacro`** modifications vs the upstream SolidWorks-exported URDF:
  - added `base_footprint` root + `base_joint` for Nav2-conventional TF
  - symmetrised left/right wheel inertials (off-diagonals zeroed; the two wheels made identical) — fixes the "robot curves when commanded straight" failure caused by SolidWorks-exported asymmetries
  - cylinder collisions on drive wheels at radius 0.10 m (reconciled with the DiffDrive plugin)
  - added `camera_link` and `camera_rgb_optical_frame` with the −π/2, 0, −π/2 optical rotation required by `apriltag_ros::solvePnP`
- **`openamrobot_description/urdf/gazebo_control.xacro`**:
  - `wheel_radius` reconciled to 0.10 m (previously inconsistent 0.11 in plugin vs 0.10 in collisions)
  - `child_frame_id` changed from `base_link` to `base_footprint`
  - lidar range adjusted from 0.40-10 m to 0.15-12 m
  - added RGB camera sensor (640×480 @ 15 Hz, horizontal_fov 1.2 rad), `gz_frame_id=camera_rgb_optical_frame`
  - relative topic names so the bridge works under namespacing
- **`openamrobot_gazebo/config/gz_bridge.yaml`** extended with `/camera/image_raw`, `/camera/camera_info`, `/joint_states`.
- **`openamrobot_gazebo/launch/gz_simulator.launch.py`** now accepts `world`, `spawn_x`, `spawn_y`, `spawn_yaw` launch arguments. Spawn z fixed to `0.0` (the URDF root `base_footprint` is at ground level — non-zero z made the drive wheels float).
- **`openamrobot_nav2/config/nav2_params.yaml`** — Nav2 stack tuned for the OpenAMRobot platform:
  - NavfnPlanner with `use_astar: true`, `tolerance: 1.0`
  - RegulatedPurePursuitController, `desired_linear_vel: 0.55 m/s`
  - costmap `cost_scaling_factor: 8.0`, `inflation_radius: 0.45`
  - `velocity_smoother.max_decel = -0.5` softened from `-1.2` for the caster meshes
  - `collision_monitor.FootprintApproach.enabled = false` to avoid phantom near-obstacle stops during fast rotations
- **`openamrobot_nav2/config/slam_toolbox_params.yaml`** — SLAM Toolbox in mapping mode, `max_laser_range: 10.0`, `base_frame: base_footprint`.
- **`openamrobot_docking/config/dock_trigger.yaml`** — defaults for the 4-phase pipeline (`staging_distance: 2.5`, `docking_distance: 0.9`, `drive_speed: 0.05`, `filter_num_samples: 40`, `spin_kp: 1.5`, `spin_max_omega: 0.3`, `line_yaw_kp: 2.5`, `line_lookahead_distance: 0.3`, `visual_servo_distance: 1.4`, plus the scan parameters `scan_rotation_speed`, `scan_consecutive_target`, `scan_centring_tolerance`, `scan_centring_kp`). Removed: `realign_*` and `auto_cal_*`.
- **`openamrobot_description/launch/launch.py`** — static `odom→base_link` TF replaced with `odom→base_footprint` to align with the new TF root.

### Removed

- The 4-state reverse-and-realign safety loop in `dock_trigger.py` (caused convergence loops; replaced by the continuous pure-pursuit controller).
- The exponential low-pass auto-calibration on perpendicular yaw in `dock_trigger.py` (replaced by the incremental running-mean filter that is stable without an arbitrary blend coefficient).
- All `realign_*` and `auto_cal_*` parameters from `config/dock_trigger.yaml`.

### Documentation

- **Top-level docs** organised under `docs/`:
  - `getting_started/00_workspace_setup.md`, `getting_started/01_quickstart_docking_sim.md`
  - `architecture/01_repo_layout.md` — repo + dependency graph + what-goes-where rule
  - per-domain pointers: `docs/docking/`, `docs/simulation/`, `docs/navigation/`, `docs/safety/`
- **Package docs** under `ros2/src/openamrobot_docking/docs/`:
  - 13 in-depth engineering documents (00 → 12), including `08_legacy_sequencer.md` (4-phase walkthrough), `09_troubleshooting.md` (symptom → cause → fix matrix), `12_lessons_learned.md` (24-lesson pedagogical write-up)
  - `legacy/` subfolder preserving the 9 original `controlled_approach`-era docs verbatim
- **AUTHORS.md** — full attribution chain (Brawner → Dhakal → Indulkar → this revision, plus Alex for the platform monorepo scaffolding).
- **NOTICE.md** — third-party assets and the OpenAMRobot URDF/mesh provenance documented.

### Maintenance

- Migrated from the standalone `openamrobot-docking` repository into this monorepo (`openamr-platform-sw`). Code locations:
  - `omr_description/` → `ros2/src/openamrobot_description/`
  - `openamrobot_docking/` → `ros2/src/openamrobot_docking/`
  - `openamrobot_docking/simulation/config/nav2_sim_full.yaml` split into `openamrobot_nav2/config/nav2_params.yaml` (no docking_server) and `openamrobot_docking/config/dock_trigger.yaml` (the docking sequencer's own params)
  - `openamrobot_docking/simulation/config/ros_gz_bridge.yaml` merged into `openamrobot_gazebo/config/gz_bridge.yaml`
  - `openamrobot_docking/simulation/worlds/docking_world.sdf` → `openamrobot_docking/worlds/docking_scenario.sdf`
- `openamrobot_docking/package.xml` extended with platform-internal dependencies (`openamrobot_description`, `openamrobot_gazebo`, `openamrobot_nav2`) plus runtime deps (`apriltag_ros`, `apriltag_msgs`, `slam_toolbox`, `ros_gz_*`, `xacro`).
- `openamrobot_docking/CMakeLists.txt` updated to install `worlds/` and `models/` and to drop the AprilTag panel texture into the model's `materials/textures/` subdir.
