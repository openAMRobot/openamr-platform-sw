# Headless scan orientation regression (#165)

Use Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic with working headless EGL,
Bash, GNU coreutils and util-linux. Start in the repository root in a fresh
shell. On a Jazzy installation with ROS apt sources configured, the test
uses these packages and their dependencies.

```bash
sudo apt install python3-colcon-common-extensions python3-pytest python3-yaml \
  ros-jazzy-ros-base ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
  ros-jazzy-tf2-ros-py ros-jazzy-nav2-controller ros-jazzy-nav2-graceful-controller \
  ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-nav2-rotation-shim-controller \
  ros-jazzy-nav2-dwb-controller
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2/src --symlink-install --packages-up-to \
  openamrobot_nav2 openamrobot_clearance_trials openamrobot_perception openamrobot_gazebo
source install/local_setup.bash
```

Build clearance_trials explicitly for its scene generator. It already depends
on openamrobot_nav2, so the test adds no reverse package dependency.

Run one headless check from the same directory.

```bash
python3 ros2/src/openamrobot_nav2/test/test_scan_orientation_sim.py
```

The first line names a fresh system temporary directory. Pass
`--output /path/to/parent` to retain runs elsewhere. Inspect simulation.log,
inputs/model.diff (normalized XML), runs/*/cleanup.log and result.json.
Append `--yaw-zero` to change only the generated LiDAR joint yaw.
Expect GREEN (0) normally and RED (10) with expected_yaw_zero_signature
true for the control. BLOCKED (20) indicates unavailable prerequisites or
insufficient live evidence. ERROR (30) includes corrupt data, invalid controls
and failed cleanup. Allow 240 seconds for simulation, 10 for forced shutdown
and 30 for analysis. Use a dedicated simulation host.
The runner ignores ROS_DOMAIN_ID and chooses a local domain (30–94).
Set SCAN165_DOMAIN_ID to reserve a specific unused domain (30–99).
An advisory lock excludes concurrent runs on that domain. A Linux UDP table check
blocks occupied default DDS ports, followed by a two-second graph probe. Discovery can miss late
participants, so keep the domain exclusive until cleanup. Lifecycle calls
use a fresh service prefix per run. The same UUID isolates Gazebo partitions
even when concurrent pytest sessions use identical temporary directory names.
Pytest runs both the original and yaw-zero models. The latter must return 10
with the expected yaw-zero signature. To check partition naming without ROS:

```bash
python3 -m unittest discover -s ros2/src/openamrobot_nav2/test -p test_scan_partition.py
```

The box face is 1.00 m ahead of the start, 0.67 m from the sensor.
Limit translation to 4 mm and heading drift to one degree to keep the
three-degree beam window inside the 0.66–0.68 m band. The shipped local
costmap stays at 3 m square. The last five grids must fall inside the
paired scan window and the odometry TF interval.

```bash
python3 -m pytest -q ros2/src/openamrobot_nav2/test/test_scan_{geometry,orientation_sim}.py
```
