# openamrobot_description

ROS 2 robot description package for the **OpenAMRobot** mobile base — differential-drive platform with four passive caster wheels and a 2D LiDAR sensor.

Contains: URDF/Xacro model, STL meshes, Gazebo plugins (in xacro), and RViz visualization launch.

## Contents

```
openamrobot_description/
├── launch/
│   └── launch.py               ← RViz + robot_state_publisher (no simulator)
├── meshes/
│   ├── collision/              ← legacy SolidWorks STLs (not used by the URDF; robot.sdf only)
│   ├── visual/                 ← 2.0 base visual meshes, generated (see below)
│   └── PROVENANCE.yaml         ← inputs, versions, parameters and classes of the visual meshes
├── urdf/
│   ├── robo_urdf.urdf.xacro    ← main robot model (includes camera_link + camera_optical_frame)
│   ├── gazebo_control.xacro    ← Gazebo plugins (diff-drive, LiDAR, RGB camera) + friction
│   ├── sensors.xacro           ← 2.0 sensor frames (Gemini 336L, IMU, TF-Luna, MB7060)
│   ├── compute.xacro           ← rev23 compute variants (xacro arg compute_variant)
│   └── robot.sdf
├── package.xml
└── setup.py
```

## Usage

Visualize the robot in RViz with interactive joint sliders:

```bash
ros2 launch openamrobot_description launch.py
```

For Gazebo simulation, see the `openamrobot_gazebo` package.

### xacro args

| Arg | Values | Default | Effect |
|---|---|---|---|
| `base_tilt` | `bt05`, `bt10`, `bt15` | `bt10` | base camera pitch 5 / 10 / 15 deg up |
| `legacy_camera` | `true`, `false` | `true` | legacy Gate A `camera_link` camera in Gazebo |
| `compute_variant` | `A`, `B` | `A` | hardware rev23 (14 Dec 2026): `A`, the standard build, adds `compute_j401_link` (Orin on the J401 carrier on cartridge ELP-L); `B`, the option, adds `compute_thor_link` (Jetson AGX Thor Developer Kit), `dcdc_ddr240_link` (Mean Well DDR-240B-24) and `lower_panel_lwp01_link` (printed lower panel LWP-01). Never both; any other value fails the expansion. Box envelopes from the rev23 data pack, fixed to `base_link`, no inertial (see `urdf/compute.xacro`). |

No launch file passes `compute_variant`, so every launch uses `A`. To see option B:
`xacro urdf/robo_urdf.urdf.xacro compute_variant:=B`.

## Visual meshes

The visual meshes are generated from the hardware CAD by `tools/cad/step_to_description_meshes.py`
(see `tools/cad/README.md`); do not edit them by hand. The chassis comes from the v0.2
full-assembly STEP of `openamr-platform-hw` (Rev B panels, 2.0 sensor mounts). Release 001 parts
in the STEP are excluded, and the 2.0 components of BOM Issue 7.14 (27 Oct 2026, with 1 Nov changes) are simplified envelopes:

| Mesh | Link | Content |
|---|---|---|
| `base_chassis.stl` | `base_link` | base plate, panels, supports, brackets, LiDAR support and spacer, sensor and camera mounts, motor driver mount, STM32 click mount plate |
| `base_covers.stl` | `base_link` | plastic cover and flanges; material `chassis_cover` satin aluminium #C9CDD1 (colour scheme of 14 Dec 2026, target look, not yet in the rev23 drawings and BOM) |
| `base_equipment.stl` | `base_link` | ZLAC8015D, Jetson Orin NX on J401, NUCLEO-H723ZG (as in the CAD), battery cell-group envelope on the rear deck (314 x 140 x 210 mm, front face 2 mm behind the centre bracket, computed by the converter; provisional, dimensions not released), base E-stop and RESET in the release 001 button holes (placeholders) |
| `hub_motor_wheel.stl` | `left_wheel_link`, `right_wheel_link` (yaw pi) | ZLLG80ASM250-L-B hub motor wheel, brake side inboard |
| `caster.stl` | `fl/fr/bl/br_caster_link` | LPA-VSTH 35K castor with its wheel |
| `lidar.stl`, `base_camera.stl`, `ultrasonic.stl`, `tof.stl`, `imu.stl` | sensor links | RPLIDAR S3, Gemini 336L, MB7060, TF-Luna, ICM-42688-P board (TDK EV_ICM-42688-P in 2.0; the board envelope is the outline of the 6DOF IMU 14 Click instance in the STEP); the pose is the frame |

The base E-stop (XB4BS8445) and RESET button (XB4BW36B5) are in `base_equipment.stl`, centred on the
axes of the release 001 red and green button holes in the front panel (P-03 rev20.0 item 24); their
geometry is a placeholder from datasheet dimensions. Not modelled (no position in P-03 rev19.7 or
E-01): safety relay, contactors, main fuse and disconnect, wireless charging receiver. Collision geometry, inertials
and frames are unchanged. The converter also writes `build/base_visual.glb` for the docs roadmap
pages, one node per CAD part or component envelope with glTF extras (id, name, class, source,
BOM 7.14 row, provisional); `meshes/PROVENANCE.yaml` lists the nodes under `glb.nodes`. Test: `python3 -m pytest test/test_description_meshes.py`.

## Robot Model

Masses and inertias: every link below reads its inertial from `config/roadmap_mass_export.yaml` (the roadmap model export,
each part counted once on the link where it sits; `test/test_base_mass.py` checks the expanded URDF against it). No mass is
written into this table or the xacro by hand. `urdf/robot.sdf` is the legacy SolidWorks SDF, not used by any launch file and not
a mass source.

Three masses, three names (pinned export: openamrobot-docs ff8ca57, BOM Issue 7.15; design values, not weighed):

| Name | Means | Value |
|---|---|---|
| base_link mass | the inertial of `base_link` only (chassis, battery, electronics, base camera, rigid parts) | 49.948 kg |
| complete base mass | every base link with mass: base_link, both wheel links, four castor and castor-wheel links, lidar_link; what this URDF weighs | 58.163 kg |
| whole-robot mass | complete base plus lift, lift carriage, arms, sensors and equipment (openamr-upperbody-sw links, not in this URDF) | 87.11 kg |

The test checks that the expanded URDF has one inertial per link, that its total is the complete base mass, and that no
part on a wheel, castor or LiDAR link is also counted on base_link.

**Provisional hub motor inertial (owner decision 10 Nov 2026).** Each wheel link carries the whole ZLLG80 hub motor,
3.45 kg, stator included, although only the rotor and tyre spin. This is valid for description, TF and integration work and
for the complete base mass and centre of mass. It is not valid for dynamics acceptance (braking, motor effort, wheel
contact). TODO(Alex): replace it with the ZLTECH rotor/stator split or a bounded estimate, in the docs mass ledger first,
then re-pin. The note is recorded in `config/roadmap_mass_export.source.yaml` and checked by `test/test_base_mass.py`.

| Link | Mass from the export | Collision Geometry |
|---|---|---|
| `base_link` | chassis, battery, electronics, base camera, rigid parts | box |
| `left_wheel_link` / `right_wheel_link` | ZLLG80 hub motor each | Cylinder r=0.11 m |
| `fl/fr/bl/br_caster_link` | LPA-VSTH 35K bracket and swivel head | STL mesh |
| `fl/fr/bl/br_wheel_link` | castor wheel | Sphere r=0.026 m |
| `lidar_link` | RPLIDAR S3 | cylinder |
| `camera_link` | none (legacy Gate A IMX708 frame, massless) | none |
| `camera_optical_frame` | — (optical convention frame) |

**Sensor — LiDAR:** 2D GPU LiDAR — 360°, 10 m max range, 10 Hz, Gaussian noise σ=0.001 m.

**Sensor — Camera:** Forward-facing RGB camera mounted at `xyz="0.35 0 0.20"` on `base_link` — 640×480, 30 Hz, 60° HFOV, 0.05–15 m range, topic `/rgb_image`, Gaussian noise σ=0.005. Frame `camera_optical_frame` follows ROS optical convention.
