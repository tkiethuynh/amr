# URDF — AMR Base Chassis Description (`amr_description`)

Ackermann-steering URDF/Xacro model for the **v3.1 Cleanup Sculpted Open Exo-Cage (`195.5 mm` overall height)** following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle), packaged as a ROS 2 `ament_cmake` package (`amr_description`) with upper-deck/sensor frames (`0.00 mm` CAD drift), rotating `lidar_body_link`, `ros2_control` interfaces, and Gazebo Sim plugins.

## Files
- [`package.xml`](package.xml) & [`CMakeLists.txt`](CMakeLists.txt) — ROS 2 `amr_description` package definition (`ament_cmake`).
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`, `loaded_stack`, `camera_mode`, `include_gazebo`, `controllers_file`, `lidar_yaw`, `imu_yaw`).
- [`amr_base.urdf`](amr_base.urdf) — Offline hardware (`include_gazebo:=false`, `camera_mode:=pi_cam_v2`) URDF snapshot regenerated with `xacro` (*not* installed by `CMakeLists.txt`; always evaluate `amr_base.urdf.xacro` via `xacro` for Gazebo/ROS launches).
- [`config/amr_controllers.yaml`](config/amr_controllers.yaml) — `ros2_control` `controller_manager` + `ackermann_steering_controller` config for **ROS 2 Jazzy+ / Gazebo Harmonic** (`[right, left]` joint order, `0.116 m` kingpin steering track, `0.5 s` `reference_timeout`, `TwistStamped` `~/reference`).
- [`config/amr_controllers_humble.yaml`](config/amr_controllers_humble.yaml) — Equivalent **ROS 2 Humble** controller config for **Jetson Nano 2GB** (`JetPack 4.6` / `L4T R32.7` container, standardized on `use_stamped_vel: true`).
- `meshes/*.stl` — 6 watertight binary STL meshes copied from `cad/stl/` (scaled `0.001` mm -> m):
  - [`meshes/stock_metal_base_no1.stl`](meshes/stock_metal_base_no1.stl) (`NO. 1` `2.0 mm` flat stamped metal base)
  - [`meshes/exo_lower_tub.stl`](meshes/exo_lower_tub.stl) (`Z_ground = 56.0–99.0 mm`)
  - [`meshes/exo_upper_deck.stl`](meshes/exo_upper_deck.stl) (`Z_ground = 99.0–137.5 mm`)
  - [`meshes/exo_lidar_crown.stl`](meshes/exo_lidar_crown.stl) (`Z_ground = 137.5–145.0 mm`)
  - [`meshes/camera_v2_mount.stl`](meshes/camera_v2_mount.stl) (default `camera_mode:=pi_cam_v2`)
  - [`meshes/realsense_d435i_mount.stl`](meshes/realsense_d435i_mount.stl) (used when `camera_mode:=realsense_d435i`)

## Kinematic & Physical Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Wheelbase** | `0.137 m` (`137 mm`) | Rear axle (`X=0`) to front steering kingpins (`X=0.137`) |
| **Rear Track** | `0.15485 m` (`154.85 mm`) | Wheel center-to-center (`(182.0 + 127.7)/2 mm`) |
| **Front Kingpin / Tire Track** | `0.116 m` / `0.1436 m` | Kingpins at `Y = ±0.058 m` (`steering_track_width: 0.116`); `0.0138 m` wheel offset |
| **Wheel Radius / Width** | `0.0325 m` / `0.02715 m` | `Ø65 × 27.15 mm` tires |
| **Ground Clearance** | `0.019 m` (`19 mm`) | `NO. 1` steel plate bottom sits at `Z = -0.0135 m` in `base_link` |
| **Steering Limits** | `±0.44 rad` (`±25.2°`) | Inner-wheel limit for `0.35 m` min turning radius (`0.373 rad` centerline, `0.439 rad` inner, `0.324 rad` outer) |
| **Total Mass** | `1.570 kg` / `0.640 kg` | Loaded v3.1 Exo-Cage (`loaded_stack:=true`: `1.180 kg` `base_link` + `0.170 kg` `lidar_body_link` + `0.180 kg` wheels + `0.040 kg` knuckles = `1.570 kg`) / unloaded `NO. 1` base (`loaded_stack:=false`) |
| **Overall Clearance Height** | `0.1955 m` / `0.2854 m` | Turret top `195.5 mm`; vertical TP-Link Archer T2U Plus `5 dBi` Wi-Fi whip reaches `285.4 mm` (`X = -0.0225, Y = +0.0080`, included in visual & collision; mask the `~6.4°` rear sector at `80.9 mm` with `laser_filters` on `/scan`) |
| **Rear Drive Effort / Vel** | `0.20 N·m` / `49.2 rad/s` | `0.061 N·m` continuous (`5 W` @ `3000 RPM`, `1:4.5`), `1.6 m/s` loaded speed |

## v3.1 Exo-Cage Frame Tree (`0.00 mm` CAD Sync)
```text
base_footprint (Z = 0.000 m, ground)
  └── base_link (Z = +0.0325 m, rear axle center)
        ├── rear_left_wheel_link      (continuous, axis Y, Y = +0.077425 m)
        ├── rear_right_wheel_link     (continuous, axis Y, Y = -0.077425 m)
        ├── front_left_steering_link  (revolute ±0.44 rad, X = +0.137, Y = +0.058 m)
        │     └── front_left_wheel_link   (passive continuous, axis Y, Y = +0.0138 m)
        ├── front_right_steering_link (revolute ±0.44 rad, X = +0.137, Y = -0.058 m)
        │     └── front_right_wheel_link  (passive continuous, axis Y, Y = -0.0138 m)
        └── deck1_mount_link (fixed, X = 0.0, Z = +0.0265 m -> exo_lower_tub floor top Z_ground = 0.0590 m)
              ├── imu_link         (fixed, xyz = "0.0758 -0.0145 0.0068", yaw = imu_yaw (-pi/2) -> world (0.0758, -0.0145, 0.0658))
              └── deck2_mount_link (fixed, Z = +0.0430 m -> exo_upper_deck floor top Z_ground = 0.1020 m)
                    ├── camera_link (fixed; pi_cam_v2: "0.1444 0 0.0204" -> Z_ground = 0.1224 m; realsense_d435i: "0.1435 0 0.0125" -> Z_ground = 0.1145 m)
                    │     └── camera_optical_frame (REP-103 optical orientation: rpy = -pi/2 0 -pi/2)
                    └── deck3_mount_link (fixed, Z = +0.0385 m -> exo_lidar_crown top Z_ground = 0.1405 m)
                          └── laser_frame (fixed, xyz = "0.0580 0.0 0.0490", yaw = lidar_yaw -> world (0.0580, 0.0, 0.1895))
                                └── lidar_body_link (0.170 kg visual + collision rotating with lidar_yaw, Z_ground = 0.1415..0.1955 m)
```
- **Camera Modes (`camera_mode` arg)**:
  - Default **`pi_cam_v2`**: uses `camera_v2_mount.stl`, places `camera_link` at world `(0.1444, 0.0, 0.1224)`, and configures Gazebo `rpi_camera_v2` (`1.085 rad` FOV, `640×480`).
  - Future **`realsense_d435i`**: swaps visual/collision to `realsense_d435i_mount.stl`, shifts `camera_link` to world `(0.1435, 0.0, 0.1145)`, and configures Gazebo `rgbd_camera` (`1.518 rad` FOV, `1280×720`).
- **IMU Yaw (`imu_yaw`, default `-pi/2`)**: Matches the v3.1 tub rotation where the `GY-9250` 10-pin header lies along the `+Y` edge (`(75.75, -14.5) mm`). Note that GY-9250 silkscreen axis orientations vary by clone (`+X` parallel to header & `+Y` away from header corresponds to `imu_yaw:=3.14159265`); verify `/imu/data` gravity/rotation signs on the bench before EKF fusion and override `imu_yaw` if needed.
- **Bare Base Variant (`loaded_stack:=false`)**: Omits the PETG Exo-Cage meshes, upper-deck TF frames (`deck1_mount_link`..`lidar_body_link`), and upper-deck Gazebo sensors, leaving only `NO. 1` steel plate, motors, servo, bumper, and steering/wheel links (`0.640 kg`).

## Hardware `PicoBridgeSystem` Single-Servo Mapping
On physical hardware (`include_gazebo:=false`), `ackermann_steering_controller` outputs left and right steering commands $(\delta_L, \delta_R)$, while the robot has a single open-loop `50 Hz` PWM servo (`GP14`) without a position encoder. Because `ackermann_steering_controller` outputs $|\delta_{\text{inner}}| > \pi/2$ at low $v_x$ ($R < W_s/2 = 0.058\text{ m}$), `PicoBridgeSystem` uses the singularity-free sine/cotangent identity clamped to the mechanical tie-rod stop limit (`±0.373 rad`, returning $0$ when $|\delta_L + \delta_R| < 10^{-6}$):
$$\delta_c = \operatorname{clamp}\!\left(\operatorname{atan2}\!\left(2\,\operatorname{sgn}(\delta_L + \delta_R)\,\sin\delta_L \sin\delta_R,\;|\sin(\delta_L + \delta_R)|\right),\;-0.373,\;+0.373\right)$$
It synthesizes rate-limited (`5.2 rad/s`) Ackermann $(\delta_L, \delta_R)$ state feedback plus `position` and `velocity` state interfaces (`0.0` or kinematic wheel roll) for the passive `front_left_wheel_joint` and `front_right_wheel_joint` for `joint_state_broadcaster`.

## Build, Gazebo Simulation & Nav2 Integration
Build as a ROS 2 `ament_cmake` package (symlink or copy `urdf/` into `src/amr_description`):
```bash
colcon build --packages-select amr_description
source install/setup.bash
xacro "$(ros2 pkg prefix amr_description)/share/amr_description/amr_base.urdf.xacro"
```
When invoking `xacro` outside a sourced `colcon` workspace, override `mesh_prefix` and `controllers_file` with **absolute paths**:
```bash
xacro urdf/amr_base.urdf.xacro \
  mesh_prefix:="file://$(pwd)/urdf/meshes" \
  controllers_file:="$(pwd)/urdf/config/amr_controllers.yaml" \
  -o /tmp/amr_local.urdf
```
In Gazebo Harmonic (**ROS 2 Jazzy+**, requires `ros-jazzy-gz-ros2-control` on the simulation workstation—kept out of `package.xml` so `rosdep` does not pull Gazebo onto the 2 GB Jetson Nano), load `gz-sim-sensors-system` and `gz-sim-imu-system` in your world SDF, launch with `use_sim_time:=true`, and bridge `/clock`, `/scan`, `/imu/data`, `/camera/image_raw`, and `/camera/camera_info` via `ros_gz_bridge`:
```bash
ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo
```
Both controller YAMLs standardize on **`TwistStamped`** (`~/reference`) and include explicit `pose_covariance_diagonal` / `twist_covariance_diagonal` for `robot_localization` EKF:
- **ROS 2 Jazzy+**: `use_stamped_vel` does not exist upstream; set `enable_stamped_cmd_vel: true` on Nav2 (`controller_server`, `velocity_smoother`, `collision_monitor`, `behavior_server`) and remap `/cmd_vel` -> `/ackermann_steering_controller/reference`.
- **ROS 2 Humble (Jetson Nano 2GB)**: `amr_controllers_humble.yaml` sets `use_stamped_vel: true` (avoiding deprecation warnings); run `twist_stamper` with explicit remappings (`ros2 run twist_stamper twist_stamper --ros-args -r cmd_vel_in:=/cmd_vel -r cmd_vel_out:=/ackermann_steering_controller/reference`).
- **Nav2 Kinematic Limits & Controller Tuning**: Use `nav2_smac_planner::SmacPlannerHybrid` (`minimum_turning_radius: 0.35`, `DUBIN`/`REEDS_SHEPP`) paired with `RegulatedPurePursuitController` (or `MPPIController` with `Ackermann` motion model), keep `reduce_wheel_speed_until_steering_reached: false` in `amr_controllers*.yaml` (avoiding traction deadlock when `|R| < 0.35 m` saturates steering feedback), enforce `v_x <= 1.0 m/s` and `|ω_z| <= |v_x| / 0.35` in Nav2 `velocity_smoother` / `cmd_vel` mux, and remove `Spin` from `behavior_server` recovery behaviors.

For physical hardware on **Jetson Nano 2GB (ROS 2 Humble)**, RealSense D435i mounting, or rotated `180°` RPLIDAR mounting (`include_gazebo:=false`):
```bash
xacro urdf/amr_base.urdf.xacro \
  include_gazebo:=false \
  camera_mode:=realsense_d435i \
  lidar_yaw:=3.14159265

ros2 run controller_manager ros2_control_node \
  --ros-args --params-file "$(pwd)/urdf/config/amr_controllers_humble.yaml"
```
Validate the offline URDF snapshot (`urdf/amr_base.urdf` verified via ephemeral `xacro` + XML/tree/STL/inertia/world-TF/B-Rep wheel-sweep check across all 4 Xacro variants, `min_dist(base, wheels) = 8.82 mm` at `0.00 rad` and `4.96 mm` at `±0.44 rad`):
```bash
check_urdf urdf/amr_base.urdf
diff -u urdf/amr_base.urdf <(xacro urdf/amr_base.urdf.xacro include_gazebo:=false controllers_file:=config/amr_controllers.yaml)
```