# AMR (Autonomous Mobile Robot)

<p align="center">
  <img src="cad/renders/full_amr_iso.png" alt="AMR v3 Cleanup Sculpted Exo-Cage Isometric Render" width="760" />
</p>

> **URDF v3 cleanup synchronized:** `urdf/` (`amr_description`) matches the v3 Cleanup Sculpted Exo-Cage CAD (`0.00 mm` frame drift across `laser_frame`, `camera_link`, and `imu_link`), includes the 6 v3 STL meshes, and supports `camera_mode:=pi_cam_v2|realsense_d435i`. See [`urdf/README.md`](urdf/README.md).

Ackermann-steering Autonomous Mobile Robot built with an NVIDIA Jetson Nano 2GB, SLAMTEC RPLIDAR A1M8-R5, dual rear drive motors with Hall encoders, and dual TI `LMD18200` (`LM18200`) H-bridge motor drivers inside a **v3 Cleanup Sculpted Open Exo-Cage (`195.5 mm` total height)**.

## Hardware Stack

| Subsystem | Component | Key Specs |
| :--- | :--- | :--- |
| **Compute** | NVIDIA Jetson Nano 2GB Developer Kit | `5V⎓3A` USB-C, 40-pin `3.3V` GPIO/I2C/UART, MIPI-CSI2 (`J5`), `exo_upper_deck` (`Z = 99.0–137.5 mm`) |
| **Wi-Fi** | TP-Link Archer T2U Plus AC600 | Dual-band `2.4/5 GHz` USB 2.0 (`Realtek RTL8821AU`, `57.8 × 18.0 × 173.4 mm`), plugged directly into Jetson `J10` upper USB 2.0 with `5 dBi` whip vertical (hinge `12.5 mm` behind `exo_lidar_crown`, `10.0 mm` inside rear tires; body rear `7.0 mm` behind crown; tip `Z = 285.4 mm`, `~6.4°` rear LiDAR shadow) |
| **Low-Level MCU** | Raspberry Pi Pico (`RP2040`) | `20 kHz` motor PWM, `50 Hz` servo PWM, `2×` encoder ISRs, `J6` UART (`/dev/ttyTHS1`, `GP0`/`GP1`) to Jetson (`USB-CDC` fallback) (`exo_lower_tub`, top-accessible behind compact `exo_upper_deck`) |
| **IMU** | MPU9250 (`I2C0`) | 9-axis accel/gyro/mag on Pico `GP16`/`GP17` (`100–200 Hz`, `exo_lower_tub` at `(75.75, −14.5)`, south of centreline) |
| **Camera** | Raspberry Pi Camera V2 (`IMX219`) / future RealSense `D435i` | Modular forward camera bay on `exo_upper_deck` (`camera_v2_mount.stl` today → `realsense_d435i_mount.stl` later, `57.64–62.50 mm` below LiDAR scan) |
| **LiDAR** | SLAMTEC RPLIDAR A1 (`A1M8-R5`) + `STC-A0317-R01` | Open-frame `96.74 × 70.28 × 55.0 mm` teardrop (`Ø70 mm` dual-window turret, belt-drive silver motor, `RoboPeak` bottom PCB + downward `7-pin` header) on `4×` `25.0 mm` hex standoffs atop insulating `exo_lidar_crown` (`scan Z = 189.5 mm`, turret top `Z = 195.5 mm`); **`STC-A0317-R01`** (`38.0 × 20.0 mm` `CP2102` PCB — length caliper-measured by Liam 2026-11-30) cradled at `(13.0, +39.2)` |
| **Motor Drivers (×2)** | `LM18200` / `TI LMD18200T` Black QSK3786 PCB Modules | `55.6 × 35.4 mm` PCB (caliper-measured 2026-12-01) with 5-pin `2.54 mm` IN header (`+5V/GND/DIR/BRAKE/PWM`) & 4-pin `5.08 mm` OUT screw terminal & **`30.4 mm`** 7-fin heatsink (`12–55V`, `3A` cont. / `6A` peak, mounted on `exo_lower_tub` `45°` diagonal M3 slots) |
| **Drive Motors (×2)** | `RS365` DC Geared Motors + Hall Encoders (`NO. 5`) | `6–14.4V`, `1:4.5` gearbox (`54T` `NO. 7`), `24 CPR` single-channel Hall (`108/wheel rev`, `PA2.0-6P` cable, needs external pull-up `NO. 33`) |
| **Steering** | Front Ackermann `MG996R` Servo (`NO. 11`) | `4.5–6V`, `500–800mA`, `10 kg/cm`, horizontal on `NO. 13` L-brackets on flat `2 mm` metal base (`NO. 1`), upward horn (`NO. 12`), `NO. 14` sector arms on `NO. 22` standoffs |
| **Battery & Switch** | 3S 18650 Li-ion Pack (`12V 2.6Ah`, Internal BMS (unverified)) + `E-TEN1021` `15 A` Toggle Switch | `55 × 68–70 × 22 mm` (`55.0 mm` width confirmed, wires out `-Y` / right; `10.2–12.6V`, internal BMS (unverified), `10 cm` leads — swap male discharge to `XT30`) flat on `NO. 1`; **`E-TEN1021` / `KN3C-101` (`15 A`, SPST 2-pin screw-terminal, `Ø12.2 mm` M12 bushing)** on `+Y` wing at `(65.0, +66.0)` + `10 A` inline MINI fuse (`(50.2, -59.5)`) + `DC5521` external charge jack (`(64.5, -74.0)`) + `XT30` (`(75.5, -54.0)`) on `exo_lower_tub` `-Y` wing |

## Visual Overview

| Rear Isometric | RealSense D435i Variant |
| :---: | :---: |
| <img src="cad/renders/full_amr_rear_iso.png" alt="AMR Rear Isometric" width="420" /> | <img src="cad/renders/full_amr_realsense_iso.png" alt="AMR with RealSense D435i" width="420" /> |
| **Side Profile** | **Top View** |
| <img src="cad/renders/full_amr_side.png" alt="AMR Side View" width="420" /> | <img src="cad/renders/full_amr_top.png" alt="AMR Top View" width="420" /> |

### Printable Parts & Lower Tub Layout

![Printable Exo-Cage Parts Sheet](cad/renders/printable_parts_sheet.png)

<p align="center">
  <img src="cad/renders/exo_lower_tub_layout.png" alt="Lower Tub Component Layout" width="680" />
</p>

## System Design & Wiring
- [ARCHITECTURE.md](docs/ARCHITECTURE.md) — Mechanical configuration (v3.1 Cleanup Sculpted Exo-Cage atop stock `2.0 mm` flat metal base `NO. 1`), compute/MCU split, ROS strategy, and hardware gotchas
- [WIRING.md](docs/WIRING.md) — Power distribution, Raspberry Pi Pico + MPU9250 pinout, `QSK3786` 5-pin header wiring, and MIPI-CSI2 camera notes

![AMR Wiring Schematic](docs/wiring_schematic.png)

## CAD, URDF & Simulation (`cad/`, `urdf/`, `sim/`)
- [cad/src/params.py](cad/src/params.py), [cad/src/analytic_margins.py](cad/src/analytic_margins.py), [cad/src/build_production_plates.py](cad/src/build_production_plates.py), & [cad/README.md](cad/README.md) — SolidCraft-first CAD workflow (active `.sc` designs in `/home/ubuntu/ws/3dprint/amr_v31/`, see [ADR 0003](docs/adr/0003-solidcraft-primary-cad-workspace.md)) with host-side `sim2real`/margin checks and Bambu Lab A1 mini (`180 × 180 mm`) `.3mf` plate packing (`exo_lower_tub`, `exo_upper_deck`, `exo_lidar_crown`, `camera_v2_mount`)
- [urdf/amr_base.urdf.xacro](urdf/amr_base.urdf.xacro), [urdf/amr_base.urdf](urdf/amr_base.urdf), & [urdf/config/amr_controllers.yaml](urdf/config/amr_controllers.yaml) — ROS 2 `amr_description` Ackermann URDF/Xacro package (`0.137 m` wheelbase, `0.116 m` kingpin track, `±0.44 rad` steering, v3.1 Exo-Cage STL meshes, `camera_mode:=pi_cam_v2|realsense_d435i`, Gazebo & `ros2_control` ready; see [urdf/README.md](urdf/README.md))
- [sim/README.md](sim/README.md) — Reproducible simulation stack: **MuJoCo** (`sim/mujoco/`, fast Ackermann physics checks) and **Gazebo Harmonic / ROS 2 Jazzy** (`sim/gazebo/`, `amr_gazebo` with EKF, `slam_toolbox`, Nav2 `SmacPlannerHybrid` + `RegulatedPurePursuitController`), packaged in Docker (`sim/docker/`) for `msi-ubuntu` (RTX 3070)

## Official Documentation (`docs/`)

### Compute (`docs/compute/`)
- [NVIDIA_Jetson_Nano_2GB_Support_Guide.pdf](docs/compute/NVIDIA_Jetson_Nano_2GB_Support_Guide.pdf) — Official NVIDIA support guide (safety/regulatory leaflet — not an electrical rating guide)
- [NVIDIA_Jetson_Nano_2GB_User_Guide.md](docs/compute/NVIDIA_Jetson_Nano_2GB_User_Guide.md) — Hardware layout, header pinouts (`J6`, `J7`, `J11`, `J12`), and power rules

### LiDAR (`docs/lidar/`)
- [SLAMTEC_RPLIDAR_A1M8_Datasheet_v2.4.pdf](docs/lidar/SLAMTEC_RPLIDAR_A1M8_Datasheet_v2.4.pdf) — Official RPLIDAR A1M8 Datasheet (`v2.4`)
- [SLAMTEC_RPLIDAR_A1M8_UserManual_v2.0.pdf](docs/lidar/SLAMTEC_RPLIDAR_A1M8_UserManual_v2.0.pdf) — Official RPLIDAR A1M8 Development Kit User Manual (`v2.0`)
- [SLAMTEC_RPLIDAR_SDK_Manual_v1.0.pdf](docs/lidar/SLAMTEC_RPLIDAR_SDK_Manual_v1.0.pdf) — Official RPLIDAR SDK Manual (`v1.0`)

### Motor Driver (`docs/motor_driver/`)
- [TI_LMD18200_Datasheet.pdf](docs/motor_driver/TI_LMD18200_Datasheet.pdf) — Official Texas Instruments LMD18200 3A, 55V H-Bridge Datasheet (Rev. F)
- [TI_AN694_LMD18200_AppNote.pdf](docs/motor_driver/TI_AN694_LMD18200_AppNote.pdf) — Official TI Application Note AN-694 for LMD18200

### Chassis (`docs/chassis/`)
- [README.md](docs/chassis/README.md) — Chassis, motor, encoder, calibrated `NO. 1` geometry (stock `NO. 2` plate discarded 2026-12-02), and servo specifications
- [chassis_dimensions_and_specs.jpg](docs/chassis/chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](docs/chassis/motor_dimensions.png)
- [servo_dimensions.png](docs/chassis/servo_dimensions.png)
