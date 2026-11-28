# URDF — AMR Base Chassis Description (`amr_description`)

Ackermann-steering URDF/Xacro model for the `amr` 4-tier robot following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle), packaged as a ROS 2 `ament_cmake` package (`amr_description`) with upper-deck/sensor frames, rotating `lidar_body_link`, `ros2_control` interfaces, and Gazebo Sim plugins.

## Files
- [`package.xml`](package.xml) & [`CMakeLists.txt`](CMakeLists.txt) — ROS 2 `amr_description` package definition (`ament_cmake`).
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`, `loaded_stack`, `include_gazebo`, `controllers_file`, `lidar_yaw`).
- [`amr_base.urdf`](amr_base.urdf) — Offline `check_urdf` / hardware (`include_gazebo:=false`) URDF snapshot (*not* installed by `CMakeLists.txt`; always evaluate `amr_base.urdf.xacro` via `xacro` for Gazebo/ROS launches).
- [`config/amr_controllers.yaml`](config/amr_controllers.yaml) — `ros2_control` `controller_manager` + `ackermann_steering_controller` config for **ROS 2 Jazzy+ / Gazebo Harmonic** (`[right, left]` joint order, `0.116 m` kingpin steering track, `0.5 s` `reference_timeout`, `TwistStamped` `~/reference`).
- [`config/amr_controllers_humble.yaml`](config/amr_controllers_humble.yaml) — Equivalent **ROS 2 Humble** controller config for **Jetson Nano 2GB** (`JetPack 4.6` / `L4T R32.7` container, standardized on `use_stamped_vel: true`).
- [`meshes/base_chassis_plate.stl`](meshes/base_chassis_plate.stl) — Binary STL mesh exported from `cad/base_chassis.scad` (scaled `0.001` mm -> m).

## Kinematic & Physical Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Wheelbase** | `0.137 m` (`137 mm`) | Rear axle (`X=0`) to front steering kingpins (`X=0.137`) |
| **Rear Track** | `0.15485 m` (`154.85 mm`) | Wheel center-to-center (`(182.0 + 127.7)/2 mm`) |
| **Front Kingpin / Tire Track** | `0.116 m` / `0.1436 m` | Kingpins at `Y = ±0.058 m` (`steering_track_width: 0.116`); `0.0138 m` wheel offset (`170.9 mm` outer / `116.2 mm` inner front tires; confirm with calipers before finalizing Nav2 polygon) |
| **Wheel Radius / Width** | `0.0325 m` / `0.02715 m` | `Ø65 × 27.15 mm` tires |
| **Ground Clearance** | `0.019 m` (`19 mm`) | Plate bottom sits at `Z = -0.0135 m` in `base_link` |
| **Steering Limits** | `±0.44 rad` (`±25.2°`) | Inner-wheel limit for `0.35 m` min turning radius (`0.373 rad` centerline, `0.439 rad` inner, `0.324 rad` outer) |
| **Total Mass** | `1.520 kg` / `0.605 kg` | Default full 4-tier stack (`loaded_stack:=true`, CoM `(54.85, 0, 76.48) mm`) / unloaded Deck 0 (`loaded_stack:=false`) |
| **Rear Drive Effort / Vel** | `0.20 N·m` / `49.2 rad/s` | `0.061 N·m` continuous (`5 W` @ `3000 RPM`, `1:4.5`), `1.6 m/s` top speed |

## Frame Tree (Uniform `40 mm` M3 Standoffs)
```text
base_footprint (Z = 0.000 m, ground)
  └── base_link (Z = +0.0325 m, rear axle center)
        ├── rear_left_wheel_link      (continuous, axis Y, Y = +0.0774 m)
        ├── rear_right_wheel_link     (continuous, axis Y, Y = -0.0774 m)
        ├── front_left_steering_link  (revolute ±0.44 rad, X = +0.137, Y = +0.058 m)
        │     └── front_left_wheel_link   (passive continuous, axis Y, Y = +0.0138 m)
        ├── front_right_steering_link (revolute ±0.44 rad, X = +0.137, Y = -0.058 m)
        │     └── front_right_wheel_link  (passive continuous, axis Y, Y = -0.0138 m)
        └── deck1_mount_link (fixed, X = +0.043 m, Z = +0.0335 m -> 0.066 m above ground)
              ├── imu_link         (fixed, Z = +0.011 m -> 0.077 m above ground)
              └── deck2_mount_link (fixed, Z = +0.043 m -> 0.109 m above ground; Jetson Nano 2GB 117..146 mm on 5 mm standoffs)
                    ├── camera_link (fixed, X = +0.082 m, Z = +0.015 m -> 0.124 m above ground)
                    │     └── camera_optical_frame (REP-103 optical orientation)
                    └── deck3_mount_link (fixed, Z = +0.043 m -> 0.152 m above ground; LiDAR bridge)
                          └── laser_frame (fixed, Z = +0.042 m -> 0.194 m above ground, yaw = lidar_yaw; 15 mm M2.5 risers + Ø33.6 mm keyhole)
                                └── lidar_body_link (0.170 kg visual + collision rotating with lidar_yaw)
```
- **Deck 3 LiDAR Cutout Orientation**: The Deck 3 bridge plate is **`140 × 104 × 3 mm`** (`8.40 mm` X-wall and `4.40 mm` Y-wall at `4×` standoffs; `7.70 mm` rear margin and `2.15 mm` rear M2.5 web around the `Ø33.6 mm` merged motor/connector keyhole). For `lidar_yaw=0` (motor tail at `-X`), center the `Ø33.6 mm` keyhole circle at `X = -2.5 mm` (`45.5 mm` behind `laser_frame` at `X = +43.0 mm`). If rotated `180°` (`lidar_yaw:=3.14159265`), flip the symmetric Deck 3 plate `180°` (cutout at `X = +88.5 mm`).
- **Bare Deck 0 Variant (`loaded_stack:=false`)**: Omits Deck 1/2/3 geometry, upper-deck TF frames (`deck1_mount_link`..`lidar_body_link`), and all Gazebo upper-deck `<sensor>` blocks (`rplidar_a1`, `mpu6050`, `rpi_camera_v2`), yielding the `0.605 kg` unloaded chassis.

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

For physical hardware on **Jetson Nano 2GB (ROS 2 Humble)** or rotated `180°` RPLIDAR mounting, omit `controllers_file` from `xacro` (`include_gazebo:=false` skips `gz_ros2_control`) and pass the YAML directly to `ros2_control_node`:
```bash
xacro urdf/amr_base.urdf.xacro \
  include_gazebo:=false \
  lidar_yaw:=3.14159265

ros2 run controller_manager ros2_control_node \
  --ros-args --params-file "$(pwd)/urdf/config/amr_controllers_humble.yaml"
```
Validate the offline URDF snapshot and verify zero Xacro drift:
```bash
check_urdf urdf/amr_base.urdf
diff -u urdf/amr_base.urdf <(xacro urdf/amr_base.urdf.xacro include_gazebo:=false)
```
