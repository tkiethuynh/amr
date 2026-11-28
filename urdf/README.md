# URDF — AMR Base Chassis Description

Ackermann-steering URDF/Xacro model for the `amr` Deck 0 chassis following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle), including upper-deck/sensor frames, `ros2_control` interfaces, and Gazebo tire friction parameters.

## Files
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`, `loaded_stack`, `include_gazebo`).
- [`amr_base.urdf`](amr_base.urdf) — Compiled standalone URDF (generated from `amr_base.urdf.xacro`).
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
| **Total Mass** | `0.605 kg` / `1.400 kg` | Unloaded (`loaded_stack:=false`) / full 3-deck stack (`loaded_stack:=true`) |
| **Rear Drive Effort / Vel** | `0.20 N·m` / `49.2 rad/s` | `0.061 N·m` continuous (`5 W` @ `3000 RPM`, `1:4.5`), `1.6 m/s` loaded top speed |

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
        └── deck1_mount_link (fixed, X = +0.062 m, Z = +0.0305 m -> 0.063 m above ground)
              ├── imu_link         (fixed, Z = +0.008 m -> 0.071 m above ground)
              └── deck2_mount_link (fixed, Z = +0.042 m -> 0.105 m above ground)
                    ├── laser_frame (fixed, Z = +0.035 m -> 0.140 m above ground)
                    └── camera_link (fixed, X = +0.075 m, Z = +0.012 m -> 0.117 m above ground)
                          └── camera_optical_frame (REP-103 optical orientation)
```

## Usage & Validation
Default `mesh_prefix` resolves inside a ROS 2 `amr_description` package (`package://amr_description/meshes`). For standalone local testing outside a ROS workspace, pass a `file://` URI:
```bash
xacro urdf/amr_base.urdf.xacro mesh_prefix:="file://$(pwd)/urdf/meshes" loaded_stack:=true -o /tmp/amr_local.urdf
```
Or disable meshes for pure primitive geometry:
```bash
xacro urdf/amr_base.urdf.xacro use_mesh:=false
```
Validate the compiled URDF:
```bash
check_urdf urdf/amr_base.urdf
```
