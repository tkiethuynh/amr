# AMR (Autonomous Mobile Robot)

Ackermann-steering Autonomous Mobile Robot built with an NVIDIA Jetson Nano 2GB, SLAMTEC RPLIDAR A1, dual rear drive motors with Hall encoders, and dual TI LMD18200 H-bridge motor drivers.

## Hardware Stack

| Subsystem | Component | Key Specs |
| :--- | :--- | :--- |
| **Compute** | NVIDIA Jetson Nano 2GB Developer Kit | `5V⎓3A` USB-C, 40-pin `3.3V` GPIO/I2C/UART, MIPI-CSI2 (`J5`) |
| **Wi-Fi** | TP-Link Archer T2U Plus AC600 | Dual-band `2.4/5 GHz` USB 2.0 (`Realtek RTL8821AU`), `5 dBi` paddle antenna on Deck 2 `-Y` cradle |
| **Low-Level MCU** | Raspberry Pi Pico (`RP2040`) | `20 kHz` motor PWM, `50 Hz` servo PWM, `2×` encoder ISRs, USB-CDC to Jetson |
| **IMU** | MPU6050 (`I2C0`) | 6-axis accel/gyro on Pico `GP16`/`GP17` (`100–200 Hz`) |
| **Camera** | Raspberry Pi Camera V2 (`IMX219`) | Connected directly to Jetson Nano 2GB `J5` (MIPI-CSI2) |
| **LiDAR** | SLAMTEC RPLIDAR A1 (A1M8) | 360° 2D laser scanner, `5V` power, `3.3V` TTL UART / USB |
| **Motor Drivers (×2)** | GYJ-0101 (`TI LMD18200`) | `12–55V` supply, `3A` continuous (`6A` peak), Sign/Magnitude PWM |
| **Drive Motors (×2)** | `RS365` DC Geared Motors + Hall Encoders (`NO. 5`) | `6–14.4V`, `1:4.5` gearbox (`54T` `NO. 7`), `24 CPR` single-channel Hall (`108/wheel rev`, `PA2.0-6P` cable, needs external pull-up) |
| **Steering** | Front Ackermann `MG996R` Servo (`NO. 11`) | `4.5–6V`, `500–800mA`, `10 kg/cm`, mounted horizontally on `NO. 13` L-brackets on flat `2 mm` metal base (`NO. 1`) |
| **Battery** | 3S 18650 Li-ion Pack + 40A BMS | `10.2–12.6V` (`11.1V` nominal), `2.6Ah` |

## System Design & Wiring
- [ARCHITECTURE.md](docs/ARCHITECTURE.md) — Mechanical configuration (stock `2.0 mm` flat metal base `NO. 1` + `NO. 1–34` BOM), compute/MCU split, ROS strategy, and hardware gotchas
- [WIRING.md](docs/WIRING.md) — Power distribution, Raspberry Pi Pico + MPU6050 pinout, and MIPI-CSI2 camera notes

## CAD & URDF (`cad/`, `urdf/`)
- [cad/src/stock_chassis.py](cad/src/stock_chassis.py), [cad/src/upper_decks.py](cad/src/upper_decks.py), [cad/src/build_all.py](cad/src/build_all.py), & [cad/README.md](cad/README.md) — Parametric `build123d` (+ `build123d-mcp`) CAD workflow modeling the stock `2.0 mm` flat stamped metal base (`NO. 1`), stock acrylic plate (`NO. 2`), and custom printable PETG upper stack (`Decks 1–3`), exporting STEP, STL, and multi-view renders
- [urdf/amr_base.urdf.xacro](urdf/amr_base.urdf.xacro), [urdf/amr_base.urdf](urdf/amr_base.urdf), & [urdf/config/amr_controllers.yaml](urdf/config/amr_controllers.yaml) — ROS 2 `amr_description` Ackermann URDF/Xacro package (`0.137 m` wheelbase, `0.116 m` kingpin track, `±0.44 rad` steering, `1.520 kg` default 4-tier `loaded_stack`, Gazebo & `ros2_control` ready; see [urdf/README.md](urdf/README.md))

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
- [README.md](docs/chassis/README.md) — Chassis, motor, encoder, and servo specifications
- [chassis_dimensions_and_specs.jpg](docs/chassis/chassis_dimensions_and_specs.jpg)
- [motor_dimensions.png](docs/chassis/motor_dimensions.png)
- [servo_dimensions.png](docs/chassis/servo_dimensions.png)
