# URDF — AMR Base Chassis Description

Ackermann-steering URDF/Xacro model for the `amr` Deck 0 chassis following ROS REP-103 (`+X` forward, `+Y` left, `+Z` up) and REP-105 (`base_footprint` on ground -> `base_link` centered on the rear axle).

## Files
- [`amr_base.urdf.xacro`](amr_base.urdf.xacro) — Parameterized Xacro source (`use_mesh`, `mesh_prefix`).
- [`amr_base.urdf`](amr_base.urdf) — Compiled standalone URDF (generated from `amr_base.urdf.xacro`).
- [`meshes/base_chassis_plate.stl`](meshes/base_chassis_plate.stl) — Binary STL mesh exported from `cad/base_chassis.scad` (scaled `0.001` mm -> m).

## Kinematic & Physical Parameters

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Wheelbase** | `0.137 m` (`137 mm`) | Rear axle (`X=0`) to front steering kingpins (`X=0.137`) |
| **Rear Track** | `0.146 m` (`146 mm`) | Wheel center-to-center (`182 mm` outer tire width) |
| **Front Track** | `0.142 m` (`142 mm`) | Kingpins at `Y = ±0.058 m` + `0.013 m` wheel offset |
| **Wheel Radius / Width** | `0.0325 m` / `0.036 m` | `Ø65 × 36 mm` tires |
| **Ground Clearance** | `0.019 m` (`19 mm`) | Plate bottom sits at `Z = -0.0135 m` in `base_link` |
| **Steering Limits** | `±0.46 rad` (`±26.4°`) | Matches `0.35 m` (`350 mm`) minimum turning radius |
| **Total Mass** | `0.605 kg` (`605 g`) | `0.385 kg` chassis + `4× 0.045 kg` wheels + `2× 0.020 kg` knuckles |

## Frame Tree
```text
base_footprint (Z = 0.000 m, ground)
  └── base_link (Z = +0.0325 m, rear axle center)
        ├── rear_left_wheel_link   (continuous, axis Y, Y = +0.073 m)
        ├── rear_right_wheel_link  (continuous, axis Y, Y = -0.073 m)
        ├── front_left_steering_link (revolute ±0.46 rad, X = +0.137, Y = +0.058 m)
        │     └── front_left_wheel_link  (continuous, axis Y, Y = +0.013 m)
        ├── front_right_steering_link (revolute ±0.46 rad, X = +0.137, Y = -0.058 m)
        │     └── front_right_wheel_link (continuous, axis Y, Y = -0.013 m)
        └── deck1_mount_link (fixed, X = +0.062 m, Z = +0.0275 m -> 0.060 m above ground)
```

## Usage & Validation
When launching inside a ROS 2 `amr_description` package, override `mesh_prefix`:
```bash
xacro urdf/amr_base.urdf.xacro mesh_prefix:=package://amr_description/meshes -o amr_base.urdf
```
Or disable meshes for pure primitive collision/visual geometry:
```bash
xacro urdf/amr_base.urdf.xacro use_mesh:=false
```
Validate the compiled URDF:
```bash
check_urdf urdf/amr_base.urdf
```
