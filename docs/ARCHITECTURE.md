# AMR System Architecture & Redesign Plan

## 1. Mechanical Redesign (3-Deck Stack)
Designed around the Taobao Ackermann hardware (`251 × 182 × 65 mm`, `300 g` stock rated payload) using M3 standoffs and 3D-printed PETG plates sized for a **Bambu Lab A1 mini (`180 × 180 × 180 mm`)** bed:

- **Deck 0 (Custom PETG Base Chassis — [`cad/base_chassis.scad`](../cad/base_chassis.scad), [`urdf/amr_base.urdf.xacro`](../urdf/amr_base.urdf.xacro)):**
  - Stiffened `158 × 104 × 25 mm` replacement PETG base plate (`4 mm` deck + `3 mm` perimeter ribs + integrated horizontal lay-down servo brackets with captive M3 hex nut traps, printable in one piece on A1 mini) preserving stock front/rear bulkhead bolt patterns (`48×88`, `78.7`, `25×58 mm`) and adding a recessed `60 × 72 mm` 3S 18650 battery bay + `6×` Deck 1 M3 standoff bosses
  - Dual rear DC geared motors (`6–14.4 V`, `1:4.5` gearbox, `0.5 A` rated, `3000 RPM @ 12 V`, `1.6 m/s` ref)
  - Dual single-channel Hall encoders (`3.3–5 V`, `24 CPR` motor shaft = `108 counts/wheel rev`, `~1.89 mm/tick` on `65 mm` wheels)
  - Front Ackermann steering servo (`4.5–6 V`, `500–800 mA`, `10 kg·cm`) + foam bumper
- **Deck 1 (Power & Real-Time Control — `~37 mm` standoffs):**
  - 3S 18650 Li-ion pack (`10.2–12.6 V`, `2.6 Ah`, `40 A` BMS) seated low in the Deck 0 battery bay (or strapped between Deck 0/Deck 1)
  - Main power switch + `10 A` fuse
  - `5.10–5.15V / 5A` low-ripple (`< 30 mVpp`) Buck Converter #1 (Jetson Nano 2GB + RPLIDAR A1 `≥ 4.90V` margin + Pico)
  - `5V / 2–3A` Buck Converter #2 (dedicated to front steering servo)
  - `2×` GYJ-0101 (`TI LMD18200`) H-bridge motor drivers
  - `Raspberry Pi Pico` (`RP2040`) + `MPU6050` (`I2C0`)
- **Deck 2 (Compute, Vision & 360° LiDAR — `~42 mm` standoffs):**
  - `NVIDIA Jetson Nano 2GB` Developer Kit
  - `Raspberry Pi Camera V2` (`IMX219`) mounted at the front edge (`Z ≈ 117 mm`) below the LiDAR scan plane
  - `SLAMTEC RPLIDAR A1` (`96.74 × 70.28 mm`, `21.0 mm` underside motor protrusion) mounted on **`8 mm` M2.5 risers** over a **`≥ Ø35 mm` Deck 2 motor cutout** (`Z_scan = 140 mm`) for an unobstructed 360° field of view

---

## 2. Compute & Control Split

| Layer | Hardware | Responsibilities |
| :--- | :--- | :--- |
| **High-Level Brain** | **Jetson Nano 2GB** | `RPLIDAR A1` (`rplidar_ros`), MIPI-CSI2 Camera (`nvarguscamerasrc`), SLAM (`slam_toolbox` / `gmapping`), Navigation (`nav2` / `move_base`), `/cmd_vel` & `/odom` fusion |
| **Real-Time MCU** | **Raspberry Pi Pico** | `2×` hardware PWM (`20 kHz`) for `LMD18200`, `1×` `50 Hz` PWM for steering servo, `2×` ISR encoder counters, `MPU6050` I2C polling (`100–200 Hz`), PID speed loop, `500 ms` serial safety watchdog |

### Why a Dedicated MCU (`Raspberry Pi Pico`)?
1. **PWM Channels:** The robot needs 3 hardware PWM channels (`2×` motors + `1×` servo); Jetson `J6` only exposes 2 hardware PWM pins.
2. **Real-Time Encoder Counting:** At `3000 RPM`, `24 CPR` encoders produce `1,200 pulses/s` per wheel (`2,400/s` total)—Linux GPIO interrupts drop ticks under SLAM CPU load.
3. **Level-Shifter Constraints:** Jetson `J6` GPIOs pass through `TI TXB0108RGYR` level shifters, which are sensitive to external pull-ups and motor noise.
4. **Safety Watchdog:** If the Jetson freezes or reboots, the Pico asserts **protected high-side dynamic braking** (`BRAKE = HIGH, PWM = HIGH 100%, DIR = HIGH`, per `TI_LMD18200_Datasheet.pdf` p. 8) after `500 ms` without serial commands (rather than `BRAKE=HIGH, PWM=0`, which freewheel-coasts).

---

## 3. Software Strategy (Hybrid Approach)
- **Use Standard ROS Packages:** `rplidar_ros` (LiDAR), `slam_toolbox` / `gmapping` (SLAM), `nav2` / `move_base` + `teb_local_planner` (Ackermann navigation), `robot_localization` (EKF fusing wheel `/odom` + `MPU6050` `/imu/data`), and `ros2_control` (`ackermann_steering_controller`, configured in [`urdf/config/amr_controllers_humble.yaml`](../urdf/config/amr_controllers_humble.yaml) for **Jetson Nano 2GB / ROS 2 Humble** and [`urdf/config/amr_controllers.yaml`](../urdf/config/amr_controllers.yaml) for **ROS 2 Jazzy+ / Gazebo Harmonic**).
- **Custom Low-Level Glue:** Minimal Pico firmware + `amr_hardware/PicoBridgeSystem` USB-serial bridge node tailored to `LMD18200` Sign/Magnitude control, single-channel `24 CPR` Hall encoders (using RP2040 pulse-period `Δt` µs timing for clean low-speed velocity feedback at `100 Hz`), and converting dual steering commands $(\delta_L, \delta_R)$ into the single centerline angle $\delta_c$ for open-loop `GP14` servo PWM.

---

## 4. Critical Hardware Notes & Gotchas
- **Payload & Rollover Margin (`~1.4 kg` Loaded vs. `300 g` Stock Rating):** While the `4 mm` ribbed PETG Deck 0 plate handles the upper decks (`~795 g` payload, `~1.40 kg` total robot mass), the stock plastic steering knuckles, axles, and tires are rated for `300 g` payload, and the stacked CoM (`Z ≈ 68 mm`) caps static lateral rollover stability at `~1.04 g`. **Cap turning speeds to `≤ 1.0 m/s`** in `nav2` / `teb_local_planner` (`1.0² / 0.35 = 0.29 g`) to prevent traction sag and lateral tip-over.
- **3S Battery vs. LMD18200 UVLO:** The `LMD18200` is rated for `12–55 V` ($V_S$). A 3S pack runs `12.6 V` full down to `10.2 V` BMS cutoff, so start transients below `~50%` SoC can trip undervoltage cutout (`~9.5–11 V`). Solder a **`1000 µF / 25 V` low-ESR electrolytic capacitor across `VS–GND`** directly at each `LMD18200` (or upgrade drivers to `4S` LiFePO4 / low-voltage MOSFET H-bridges).
- **Single-Channel Hall Encoders:** Have **no internal pull-up** (add `4.7kΩ–10kΩ` pull-ups to `3.3V` + `INPUT_PULLUP`) and **no quadrature direction** (direction is inferred from motor `DIR`). The Pico bridge must gate/zero velocity only once pulse-period (`Δt`) confirms near-standstill (`|v| < 0.03 m/s`)—not purely while `BRAKE=HIGH`—and inflate `/odom` twist covariance at `|v| < 0.05 m/s` so rockback pulses do not corrupt EKF fusion.
- **Jetson Power:** Power via USB-C (`J2`, `5V⎓3A`) **or** `J6` 5V pins—**never both simultaneously**.
- **Separate Servo Power:** Always power the `10 kg·cm` steering servo from its own `5V` buck/BEC to prevent brownouts on the Jetson.
