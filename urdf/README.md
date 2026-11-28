# URDF — AMR Base Chassis Description (`amr_description`)

Ackermann-steering URDF/Xacro model for the `amr` Deck 0 chassis following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle), packaged as a ROS 2 `ament_cmake` package (`amr_description`) with upper-deck/sensor frames, `ros2_control` interfaces, and Gazebo Sim plugins.

## Files
- [`package.xml`](package.xml) & [`CMakeLists.txt`](CMakeLists.txt) — ROS 2 `amr_description` package definition (`ament_cmake`).
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`, `loaded_stack`, `include_gazebo`, `controllers_file`, `lidar_yaw`).
- [`amr_base.urdf`](amr_base.urdf) — Offline `check_urdf` / hardware (`include_gazebo:=false`) URDF snapshot (*not* installed by `CMakeLists.txt`; always evaluate `amr_base.urdf.xacro` via `xacro` for Gazebo/ROS launches).
- [`config/amr_controllers.yaml`](config/amr_controllers.yaml) — `ros2_control` `controller_manager` + `ackermann_steering_controller` config for **ROS 2 Jazzy+ / Gazebo Harmonic** (`[right, left]` joint order, `0.116 m` kingpin steering track, `0.5 s` `reference_timeout`).
- [`config/amr_controllers_humble.yaml`](config/amr_controllers_humble.yaml) — Equivalent **ROS 2 Humble** controller config for **Jetson Nano 2GB** (`JetPack 4.6` / `L4T R32.7` container).
- [`meshes/base_chassis_plate.stl`](meshes/base_chassis_plate.stl) — Binary STL mesh exported from `cad/base_chassis.scad` (scaled `0.001` mm -> m).

## Kinematic & Physical Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Wheelbase** | `0.137 m` (`137 mm`) | Rear axle (`X=0`) to front steering kingpins (`X=0.137`) |
| **Rear Track** | `0.146 m` (`146 mm`) | Wheel center-to-center (`182 mm` outer tire width) |
| **Front Kingpin / Tire Track** | `0.116 m` / `0.142 m` | Kingpins at `Y = ±0.058 m` (`steering_track_width: 0.116`); `0.013 m` wheel offset *(verify front outer tire width with calipers before finalizing Nav2 polygon)* |
| **Wheel Radius / Width** | `0.0325 m` / `0.036 m` | `Ø65 × 36 mm` tires |
| **Ground Clearance** | `0.019 m` (`19 mm`) | Plate bottom sits at `Z = -0.0135 m` in `base_link` |
| **Steering Limits** | `±0.44 rad` (`±25.2°`) | Inner-wheel limit for `0.35 m` min turning radius (`0.373 rad` centerline, `0.439 rad` inner, `0.324 rad` outer) |
| **Total Mass** | `1.400 kg` / `0.605 kg` | Default full 3-deck stack (`loaded_stack:=true`) / unloaded Deck 0 (`loaded_stack:=false`) |
| **Rear Drive Effort / Vel** | `0.20 N·m` / `49.2 rad/s` | `0.061 N·m` continuous (`5 W` @ `3000 RPM`, `1:4.5`), `1.6 m/s` top speed |

## Frame Tree
```text
base_footprint (Z = 0.000 m, ground)
  └── base_link (Z = +0.0325 m, rear axle center)
        ├── rear_left_wheel_link      (continuous, axis Y, Y = +0.073 m)
        ├── rear_right_wheel_link     (continuous, axis Y, Y = -0.073 m)
        ├── front_left_steering_link  (revolute ±0.44 rad, X = +0.137, Y = +0.058 m)
        │     └── front_left_wheel_link   (passive continuous, axis Y, Y = +0.013 m)
        ├── front_right_steering_link (revolute ±0.44 rad, X = +0.137, Y = -0.058 m)
        │     └── front_right_wheel_link  (passive continuous, axis Y, Y = -0.013 m)
        └── deck1_mount_link (fixed, X = +0.043 m, Z = +0.0305 m -> 0.063 m above ground)
              ├── imu_link         (fixed, Z = +0.008 m -> 0.071 m above ground)
              └── deck2_mount_link (fixed, Z = +0.042 m -> 0.105 m above ground)
                    ├── laser_frame (fixed, Z = +0.035 m -> 0.140 m above ground, yaw = lidar_yaw; 8 mm risers + Ø35 mm Deck 2 motor cutout)
                    └── camera_link (fixed, X = +0.082 m, Z = +0.012 m -> 0.117 m above ground)
                          └── camera_optical_frame (REP-103 optical orientation)
```

## Hardware `PicoBridgeSystem` Single-Servo Mapping
On physical hardware (`include_gazebo:=false`), `ackermann_steering_controller` outputs left and right steering commands $(\delta_L, \delta_R)$, while the robot has a single open-loop `50 Hz` PWM servo (`GP14`) without a position encoder. `PicoBridgeSystem` maps $(\delta_L, \delta_R)$ to the sign-preserving centerline steering angle sent to `GP14` (returning $0$ when $|\tan\delta_L + \tan\delta_R| < 10^{-6}$):
$$\delta_c = \arctan\!\left(\frac{2\tan\delta_L\tan\delta_R}{\tan\delta_L + \tan\delta_R}\right) = \operatorname{atan2}\!\left(2\,\operatorname{sgn}(\delta_L + \delta_R)\,\tan\delta_L \tan\delta_R,\;|\tan\delta_L| + |\tan\delta_R|\right)$$
and synthesizes rate-limited (`5.2 rad/s`) Ackermann $(\delta_L, \delta_R)$ state feedback for `joint_state_broadcaster`.

## Build, Gazebo Simulation & Validation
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
In Gazebo Sim (Fortress/Harmonic, requires `ros-<distro>-gz-ros2-control` on the simulation workstation—kept out of `package.xml` so `rosdep` does not pull Gazebo onto the 2 GB Jetson Nano), load `gz-sim-sensors-system` and `gz-sim-imu-system` in your world SDF, launch with `use_sim_time:=true`, and bridge `/clock`, `/scan`, `/imu/data`, `/camera/image_raw`, and `/camera/camera_info` via `ros_gz_bridge`:
```bash
ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU \
  /camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo
```
Both controller YAMLs pre-configure `use_stamped_vel: false` and explicit `pose_covariance_diagonal` / `twist_covariance_diagonal` for `robot_localization` EKF; remap Nav2 `/cmd_vel` -> `/ackermann_steering_controller/reference_unstamped`. Note: `laser_joint` `z="0.035"` (`Z_ground = 140 mm`) assumes `8.0 mm` M2.5 risers with a `≥ Ø35 mm` Deck 2 underside motor cutout (or use `22.0 mm` standoffs over an uncut Deck 2 -> `Z_scan = 154 mm`, `laser_joint` `z="0.049"`).
For physical hardware on **Jetson Nano 2GB (ROS 2 Humble)** or reversed RPLIDAR cable orientation:
```bash
xacro urdf/amr_base.urdf.xacro \
  include_gazebo:=false \
  controllers_file:="$(pwd)/urdf/config/amr_controllers_humble.yaml" \
  lidar_yaw:=3.14159265
```
Validate the compiled URDF:
```bash
check_urdf urdf/amr_base.urdf
```
