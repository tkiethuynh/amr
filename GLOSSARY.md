# AMR Hardware & sim2real

Canonical vocabulary for the Ackermann AMR v3.1 mechanical design and its `sim2real` digital twin.

## Language

**NO. 1**:
The stock `2.0 mm` stamped steel base plate (`178.0 × 110.0 mm`) that carries the axles, `RS365` drive motors, `MG996R` steering servo, and `3S 18650` battery, and anchors the printed exo-cage via `6× 35.0 mm` M3 standoffs.
_Avoid_: Base plate, bottom chassis, NO. 2

**exo_lower_tub**:
Level 1 PETG tray bolted onto **NO. 1** that houses the `LM18200` motor drivers, `Pico`, `GY-9250` IMU, Buck converters, and `E-TEN1021` switch.
_Avoid_: Lower deck, tub plate

**exo_upper_deck**:
Level 2 PETG plate supported by **exo_lower_tub** pillars that carries the `Jetson Nano 2GB`, `TP-Link Archer T2U Plus`, and camera mount.
_Avoid_: Middle deck, Jetson plate

**exo_lidar_crown**:
Level 3 PETG top plate that mounts the `RPLIDAR A1M8-R5` and `STC-A0317-R01` USB adapter above **exo_upper_deck**.
_Avoid_: Top plate, LiDAR plate

**sim2real datum**:
A kinematic, sensor, or inertial dimension (wheelbase, track, wheel radius, kingpin offset, IMU/camera/LiDAR pose, or link mass/inertia) that must remain identical between the physical CAD/hardware and `urdf/amr_base.urdf.xacro`.
_Avoid_: Nominal dimension, CAD coordinate

**r31**:
The currently printed and `build123d-mcp`-verified baseline revision of the AMR v3.1 exo-cage using `6× 35.0 mm` bought standoffs and the `GY-9250` IMU.
_Avoid_: Old version, v3 baseline
