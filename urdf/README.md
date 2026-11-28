# URDF — AMR Base Chassis Description

Ackermann-steering URDF/Xacro model for the `amr` Deck 0 chassis following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle), including upper-deck/sensor frames, `ros2_control` interfaces, and Gazebo Sim system/sensor plugins.

## Files
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`, `loaded_stack`, `include_gazebo`, `controllers_file`, `lidar_yaw`).
- [`amr_base.urdf`](amr_base.urdf) — Compiled standalone URDF (generated with default `loaded_stack:=true`, `include_gazebo:=true`).
- [`config/amr_controllers.yaml`](config/amr_controllers.yaml) — `ros2_control` `controller_manager` + `ackermann_steering_controller` configuration.
- [`meshes/base_chassis_plate.stl`](meshes/base_chassis_plate.stl) — Binary STL mesh exported from `cad/base_chassis.scad` (scaled `0.001` mm -> m).

## Kinematic & Physical Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Wheelbase** | `0.137 m` (`137 mm`) | Rear axle (`X=0`) to front steering kingpins (`X=0.137`) |
| **Rear Track** | `0.146 m` (`146 mm`) | Wheel center-to-center (`182 mm` outer tire width) |
| **Front Track** | `0.142 m` (`142 mm`) | Kingpins at `Y = ±0.058 m` + `0.013 m` wheel offset *(verify front outer tire width with calipers before finalizing Nav2 polygon)* |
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
                    ├── laser_frame (fixed, Z = +0.035 m -> 0.140 m above ground, yaw = lidar_yaw)
                    └── camera_link (fixed, X = +0.082 m, Z = +0.012 m -> 0.117 m above ground)
                          └── camera_optical_frame (REP-103 optical orientation)
```

## Hardware `PicoBridgeSystem` Single-Servo Mapping
On physical hardware (`include_gazebo:=false`), `ackermann_steering_controller` outputs left and right steering commands $(\delta_L, \delta_R)$, while the robot has a single open-loop `50 Hz` PWM servo (`GP14`) without a position encoder. `PicoBridgeSystem` maps $(\delta_L, \delta_R)$ to the sign-preserving centerline steering angle sent to `GP14`:
$$\delta_c = \operatorname{atan2}\!\left(2 \tan\delta_L \tan\delta_R,\;\operatorname{sgn}(\delta_L)\left(|\tan\delta_L| + |\tan\delta_R|\right)\right)$$
(falling back to $0$ when $\delta_L = \delta_R = 0$), and synthesizes rate-limited (`5.2 rad/s`) Ackermann $(\delta_L, \delta_R)$ state feedback for `joint_state_broadcaster`.

## Usage & Validation
Default `mesh_prefix` resolves inside a ROS 2 `amr_description` package (`package://amr_description/meshes`). Override `mesh_prefix` and `controllers_file` when launching outside a ROS workspace:
```bash
xacro urdf/amr_base.urdf.xacro \
  mesh_prefix:="file://$(pwd)/urdf/meshes" \
  controllers_file:="$(pwd)/urdf/config/amr_controllers.yaml" \
  -o /tmp/amr_local.urdf
```
For physical hardware (`PicoBridgeSystem` without Gazebo plugins) or reversed RPLIDAR cable orientation:
```bash
xacro urdf/amr_base.urdf.xacro include_gazebo:=false lidar_yaw:=3.14159265
```
Validate the compiled URDF:
```bash
check_urdf urdf/amr_base.urdf
```
