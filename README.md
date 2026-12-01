# AMR (Autonomous Mobile Robot)

Ackermann-steering Autonomous Mobile Robot built with an NVIDIA Jetson Nano 2GB, SLAMTEC RPLIDAR A1M8-R5, dual rear drive motors with Hall encoders, and dual TI `LMD18200` (`LM18200`) H-bridge motor drivers inside a **Low-Profile Sculpted Open Exo-Cage (`188.5 mm` total height)**.

## Hardware Stack

| Subsystem | Component | Key Specs |
| :--- | :--- | :--- |
| **Compute** | NVIDIA Jetson Nano 2GB Developer Kit | `5V⎓3A` USB-C, 40-pin `3.3V` GPIO/I2C/UART, MIPI-CSI2 (`J5`), `exo_upper_deck` (`Z = 99.0–127.5 mm`) |
| **Wi-Fi** | TP-Link Archer T2U Plus AC600 | Dual-band `2.4/5 GHz` USB 2.0 (`Realtek RTL8821AU`, `57.8 × 18.0 × 173.4 mm`), plugged directly into Jetson `J10` upper USB 2.0 with `5 dBi` whip vertical (hinge `12.5 mm` behind `exo_lidar_crown`, `10.0 mm` inside rear tires; body rear `7.0 mm` behind crown; tip `Z = 278.4 mm`, `~6.4°` rear LiDAR shadow) |
| **Low-Level MCU** | Raspberry Pi Pico (`RP2040`) | `20 kHz` motor PWM, `50 Hz` servo PWM, `2×` encoder ISRs, USB-CDC to Jetson (`exo_lower_tub`, top-accessible behind compact `exo_upper_deck`) |
| **IMU** | MPU6050 (`I2C0`) | 6-axis accel/gyro on Pico `GP16`/`GP17` (`100–200 Hz`, `exo_lower_tub` centerline) |
| **Camera** | Raspberry Pi Camera V2 (`IMX219`) / future RealSense `D435i` | Modular forward camera bay on `exo_upper_deck` (`camera_v2_mount.stl` today → `realsense_d435i_mount.stl` later, `57.6–62.5 mm` below LiDAR scan) |
| **LiDAR** | SLAMTEC RPLIDAR A1 (`A1M8-R5`) + `STC-A0317-R01` | Open-frame `96.74 × 70.28 × 55.0 mm` teardrop (`Ø70 mm` dual-window turret, belt-drive silver motor, `RoboPeak` bottom PCB + downward `7-pin` header) on `4×` `25.0 mm` hex standoffs atop insulating `exo_lidar_crown` (`scan Z = 182.5 mm`, turret top `Z = 188.5 mm`); **`STC-A0317-R01`** (`38.0 × 20.0 mm` `CP2102` PCB — length caliper-measured by Liam 2026-11-30) cradled at `(13.0, +39.2)` |
| **Motor Drivers (×2)** | `LM18200` / `TI LMD18200T` Black QSK3786 PCB Modules | `59.0 × 34.5 mm` PCB (footprint not caliper-verified for the QSK3786) with 5-pin `2.54 mm` IN header (`+5V/GND/DIR/BRAKE/PWM`) & 4-pin `5.08 mm` OUT screw terminal & **`30.4 mm`** 7-fin heatsink (`12–55V`, `3A` cont. / `6A` peak, mounted on `exo_lower_tub` `45°` diagonal M3 slots) |
| **Drive Motors (×2)** | `RS365` DC Geared Motors + Hall Encoders (`NO. 5`) | `6–14.4V`, `1:4.5` gearbox (`54T` `NO. 7`), `24 CPR` single-channel Hall (`108/wheel rev`, `PA2.0-6P` cable, needs external pull-up `NO. 33`) |
| **Steering** | Front Ackermann `MG996R` Servo (`NO. 11`) | `4.5–6V`, `500–800mA`, `10 kg/cm`, horizontal on `NO. 13` L-brackets on flat `2 mm` metal base (`NO. 1`), upward horn (`NO. 12`), `NO. 14` sector arms on `NO. 22` standoffs |
| **Battery & Switch** | 3S 18650 Li-ion Pack (`12V 2.6Ah`, Internal BMS) + `NO. 34` `KCD11` Switch | `55.0 × 68.0 × 20.0 mm` (`10.2–12.6V`, internal BMS, `10 cm` leads — swap male discharge to `XT30`) flat on `NO. 1`; unfused `13.75 × 9.0 mm` switch + `DC5521` external charge-jack mount on `exo_lower_tub` `-Y` wing |

## System Design & Wiring
- [ARCHITECTURE.md](docs/ARCHITECTURE.md) — Mechanical configuration (v2 Low-Profile Sculpted Exo-Cage atop stock `2.0 mm` flat metal base `NO. 1`), compute/MCU split, ROS strategy, and hardware gotchas
- [WIRING.md](docs/WIRING.md) — Power distribution, Raspberry Pi Pico + MPU6050 pinout, `QSK3786` 5-pin header wiring, and MIPI-CSI2 camera notes

## CAD & URDF (`cad/`, `urdf/`)
- [cad/src/exo_chassis.py](cad/src/exo_chassis.py), [cad/src/stock_chassis.py](cad/src/stock_chassis.py), [cad/src/electronics.py](cad/src/electronics.py), [cad/src/camera_mounts.py](cad/src/camera_mounts.py), [cad/src/build_all.py](cad/src/build_all.py), & [cad/README.md](cad/README.md) — Parametric `build123d` (+ `build123d-mcp`) CAD workflow modeling the calibrated stock `NO. 1`/`NO. 2` kit and printable PETG v2 Low-Profile Sculpted Exo-Cage (`exo_lower_tub`, `exo_upper_deck`, `exo_lidar_crown`, `exo_rear_spacer_27mm`, and modular camera mounts) with Bambu Lab A1 mini (`180 × 180 mm`) STL exports
- [urdf/amr_base.urdf.xacro](urdf/amr_base.urdf.xacro), [urdf/amr_base.urdf](urdf/amr_base.urdf), & [urdf/config/amr_controllers.yaml](urdf/config/amr_controllers.yaml) — ROS 2 `amr_description` Ackermann URDF/Xacro package (`0.137 m` wheelbase, `0.116 m` kingpin track, `±0.44 rad` steering, Gazebo & `ros2_control` ready; see [urdf/README.md](urdf/README.md))

## Official Documentation (`docs/`)

### Compute (`docs/compute/`)
- [NVIDIA_Jetson_Nano_2GB_Support_Guide.pdf](docs/compute/NVIDIA_Jetson_Nano_2GB_Support_Guide.pdf) — Official NVIDIA support & electrical rating guide
- [NVIDIA_Jetson_Nano_2GB_User_Guide.md](docs/compute/NVIDIA_Jetson_Nano_2GB_User_Guide.md) — Hardware layout, header pinouts (`J6`, `J7`, `J11`, `J12`), and power rules

### LiDAR (`docs/lidar/`)
- [SLAMTEC_RPLIDAR_A1M8_Datasheet_v2.4.pdf](docs/lidar/SLAMTEC_RPLIDAR_A1M8_Datasheet_v2.4.pdf) — Official RPLIDAR A1M8 Datasheet (`v2.4`)
- [SLAMTEC_RPLIDAR_A1M8_UserManual_v2.0.pdf](docs/lidar/SLAMTEC_RPLIDAR_A1M8_UserManual_v2.0.pdf) — Official RPLIDAR A1M8 Development Kit User Manual (`v2.0`)
- [SLAMTEC_RPLIDAR_SDK_Manual_v1.0.pdf](docs/lidar/SLAMTEC_RPLIDAR_SDK_Manual_v1.0.pdf) — Official RPLIDAR SDK Manual (`v1.0`)

### Motor Driver (`docs/motor_driver/`)
- [TI_LMD18200_Datasheet.pdf](docs/motor_driver/TI_LMD18200_Datasheet.pdf) — Official Texas Instruments LMD18200 3A, 55V H-Bridge Datasheet (Rev. F)
- [TI_AN694_LMD18200_AppNote.pdf](docs/motor_driver/TI_AN694_LMD18200_AppNote.pdf) — Official TI Application Note AN-694 for LMD18200

### Chassis (`docs/chassis/`)
- [README.md](docs/chassis/README.md) — Chassis, motor, encoder, calibrated `NO. 1`/`NO. 2` geometry, and servo specifications
- [chassis_dimensions_and_specs.jpg](docs/chassis/chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](docs/chassis/motor_dimensions.png)
- [servo_dimensions.png](docs/chassis/servo_dimensions.png)
