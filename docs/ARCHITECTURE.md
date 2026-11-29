# AMR System Architecture & Redesign Plan

## 1. Mechanical Configuration (Stock `2 mm` Flat Metal Base + Upper Stack)
Built on the complete stock Taobao Ackermann frame-and-motors kit (**`NO. 1` to `NO. 34`**, `251 × 182 × 65 mm`, `605 g`, `300 g` stock rated payload) with standard **`45 mm` M3 standoffs** (Deck 0 -> Deck 1) and **`40 mm` M3 standoffs** (Deck 1 -> Deck 2 -> Deck 3), plus upper plates sized for a **Bambu Lab A1 mini (`180 × 180 × 180 mm`)** bed:

- **Deck 0 (Stock `2.0 mm` Flat Metal Base — `NO. 1`, [`docs/chassis/README.md`](chassis/README.md)):**
  - Stock **`2.0 mm` flat stamped metal plate (`NO. 1`)** with mounting holes only (**no** 3D-printed steps, ribs, or integrated servo cradle; see [`cad/src/stock_chassis.py`](../cad/src/stock_chassis.py) & [`cad/README.md`](../cad/README.md))
  - Dual rear `RS365` DC geared motors (`NO. 5`, `6–14.4 V`, `1:4.5` gearbox, `54T` gears `NO. 7`, `0.5 A` rated, `3000 RPM @ 12 V`, `1.6 m/s` ref, `PA2.0-6P` Dupont harnesses) on brackets (`NO. 6`)
  - Dual single-channel Hall encoders (`3.3–5 V`, `24 CPR` motor shaft = `108 counts/wheel rev`, `~1.89 mm/tick` on `65 mm` wheels `NO. 3`; **`2×` `NO. 33` pull-up resistors included in kit** — verify value with multimeter)
  - Front Ackermann steering (`MG996R` servo `NO. 11`, `4.5–6 V`, `500–800 mA`, `10 kg·cm`) mounted horizontally on `2×` L-brackets (`NO. 13`) with upward (`+Z`) plastic horn (`NO. 12`), ball-joint tie rods (`NO. 15`), and foam bumper (`NO. 4`)
- **Deck 1 (Power & Real-Time Control — Stock Acrylic Plate `NO. 2` or Custom `144 × 104 × 3 mm` PETG Plate, `Z = 66–69 mm`):**
  - Bolts directly onto stock `NO. 1` flat metal base holes via **`45 mm` M3 standoffs** (`(-13, ±44)`, `(+35, ±44)`, `(+73.9, ±39.35)`, `(+110, ±29)`) with **zero drilling of steel**, clears `65 mm` tires, includes dual wiring slots (`X = +13`, `+76 mm`), dedicated PCB mounting holes/slots for every Deck 1 board (`Raspberry Pi Pico` `4× M2` `47 × 11.4 mm`, `MPU6050 GY-521` `2× M3` `15.5 mm`, `2× GYJ-0101 LMD18200` `M2.5` X-adjustment slots, dual buck M3/zip-tie slots), and a snap-in cutout for the included **`NO. 34` rocker power switch** (`(54.5, -42.0)`)
  - 3S 18650 Li-ion pack (`10.2–12.6 V`, `2.6 Ah`, `40 A` BMS) seated low on the flat metal Deck 0 between the rear gearbox and front steering (`X ∈ [+29, +87]`)
  - Included **`NO. 34` main rocker switch** + external inline **`10 A` fuse** (verify switch DC rating before full motor load)
  - `5.10–5.15V / 5A` low-ripple (`< 30 mVpp`) Buck Converter #1 (`(94.0, +19.5)`, Jetson Nano 2GB + RPLIDAR A1 `≥ 4.90V` margin + Pico)
  - `5V / 2–3A` Buck Converter #2 (`(94.0, -19.5)`, dedicated to front steering servo)
  - `2×` GYJ-0101 (`TI LMD18200`) H-bridge motor drivers (`(46.0, +24.5)` & `(46.0, -18.5)` on `3 mm` standoffs, with `1000 µF` decoupling caps)
  - `Raspberry Pi Pico` (`RP2040`, `(-12.0, 0.0)` on `4 mm` M2 standoffs) + `MPU6050` (`GY-521`, `(11.0, -32.5)`, `I2C0`)
- **Deck 2 (Compute & Modular Forward Camera Bay — `4× M3 × 40 mm` standoffs, `Z = 109–112 mm`, [`cad/src/upper_decks.py`](../cad/src/upper_decks.py)):**
  - `162 × 104 × 3 mm` PETG plate (`X ∈ [-27, +135]`, Bambu Lab A1 mini bed-ready) with coaxial `4×` outer M3 standoff holes (`X ∈ {-13, +103}`, `Y = ±44 mm`, coaxial with stock `NO. 1` rear bulkhead holes and `6.4 mm` Y-wall) plus a universal forward camera bay ahead of `(+103, ±44)` (`CAM_BAY_REAR_M3` at `(103.0, ±22.5)`, `CAM_BAY_FRONT_M3` at `(122.5, ±18.0)`, and centered `1/4"-20` tripod hole at `(122.5, 0.0)`)
  - `NVIDIA Jetson Nano 2GB` Developer Kit (`80 × 100 × 29 mm` on `5 mm` M2.5 standoffs, `100 mm` I/O edge facing `-X` rear at `X = +3 mm`, `J5` MIPI-CSI2 on `+Y` left edge routing forward via `CAM_FFC_SLOT` at `(91.0, 0.0)`, `J6` 40-pin on `-Y` right edge, heatsink top at `Z = 146 mm`)
  - **Wi-Fi (`TP-Link Archer T2U Plus AC600`, `Realtek RTL8821AU`)**: Seated in the printable `-Y` Deck 2 side cradle ([`wifi_t2u_mount.stl`](../cad/stl/wifi_t2u_mount.stl), `X ∈ [82, 128]`, `Y ∈ [-75.9, -52.5]`) connected via a `15–20 cm` USB 2.0 pigtail to Jetson `J10` (`~1 A` shared `J9`/`J10` USB power budget; install out-of-tree `morrownr/8821au-20210708` DKMS driver on JetPack 4.x / Linux `4.9`). With the `155 mm` `5 dBi` paddle folded `180°` rearward (`-X`, `Z = 129–134 mm`), it stays **`58 mm` below the `Z = 194 mm` LiDAR scan plane**, clears both cameras, and stays inside the `±91 mm` rear tire track. Note: when adding a 4th USB device later (`RealSense D435i` on `J9` USB 3.0 alongside RPLIDAR, T2U Plus, and Pico), move Pico to `J6` UART or add a Buck #1-powered USB hub.
  - **Modular Front Camera Slot (Same Deck 2 Plate for Today & Later)**:
    - **Current (`Pi Camera V2`)**: `IMX219` (`25 × 23.86 mm`) mounted upright on `3.0 mm` M2 standoffs via printable PETG L-bracket ([`camera_v2_mount.stl`](../cad/stl/camera_v2_mount.stl), `45°` support-free CSI ribbon arch, lens at `X ≈ 140 mm, Z ≈ 134 mm`, `50.1 mm` below LiDAR scan plane)
    - **Future Upgrade (`Intel RealSense D435i`)**: Unbolt `camera_v2_mount`, mount D435i (`90 × 25 × 25 mm`, `Z = 112–137 mm`, `+Y` USB-C plug clear of `(+103, +44)` standoff) via bottom `1/4"-20` tripod screw + printable rear anti-rotation brace ([`realsense_d435i_mount.stl`](../cad/stl/realsense_d435i_mount.stl) using `2× M3 × 5 mm` screws — max `3 mm` D435i thread depth), with **no Deck 2 reprinting required**
- **Deck 3 (360° LiDAR Bridge — `4× M3 × 40 mm` standoffs, `Z = 152–155 mm`, [`cad/src/upper_decks.py`](../cad/src/upper_decks.py)):**
  - `140 × 104 × 3 mm` PETG bridge plate (`12.40 mm` rear / `8.40 mm` front X-wall and `6.40 mm` Y-wall at standoffs; `7.70 mm` rear margin and `2.15 mm` rear M2.5 web around `Ø33.6 mm` motor/connector keyhole; `+6 mm` clearance above Jetson heatsink)
  - `SLAMTEC RPLIDAR A1` (`96.74 × 70.28 mm`, `21.0 mm` underside motor protrusion) mounted on **`15 mm` M2.5 risers** over a **`Ø33.6 mm` Deck 3 motor/connector keyhole** (`Z_motor_bot = 149 mm > 146 mm` Jetson top, `Z_scan = 194 mm`; cutout centered at `X = -2.5 mm` for `lidar_yaw = 0`, or flip Deck 3 `180°` / `X = +88.5 mm` for `lidar_yaw = π`) for an unobstructed 360° field of view

---

## 2. Compute & Control Split

| Layer | Hardware | Responsibilities |
| :--- | :--- | :--- |
| **High-Level Brain** | **Jetson Nano 2GB** | `RPLIDAR A1` (`rplidar_ros`), MIPI-CSI2 Camera (`nvarguscamerasrc`), SLAM (`slam_toolbox` / `gmapping`), Navigation (`nav2` / `SmacPlannerHybrid`), `/cmd_vel` & `/odom` fusion |
| **Real-Time MCU** | **Raspberry Pi Pico** | `2×` hardware PWM (`20 kHz`) for `LMD18200`, `1×` `50 Hz` PWM for steering servo, `2×` ISR encoder counters, `MPU6050` I2C polling (`100–200 Hz`), PID speed loop, `500 ms` serial safety watchdog |

### Why a Dedicated MCU (`Raspberry Pi Pico`)?
1. **PWM Channels:** The robot needs 3 hardware PWM channels (`2×` motors + `1×` servo); Jetson `J6` only exposes 2 hardware PWM pins.
2. **Real-Time Encoder Counting:** At `3000 RPM`, `24 CPR` encoders produce `1,200 pulses/s` per wheel (`2,400/s` total)—Linux GPIO interrupts drop ticks under SLAM CPU load.
3. **Level-Shifter Constraints:** Jetson `J6` GPIOs pass through `TI TXB0108RGYR` level shifters, which are sensitive to external pull-ups and motor noise.
4. **Safety Watchdog:** If the Jetson freezes or reboots, the Pico asserts **protected high-side dynamic braking** (`BRAKE = HIGH, PWM = HIGH 100%, DIR = HIGH`, per `TI_LMD18200_Datasheet.pdf` p. 8) after `500 ms` without serial commands (rather than `BRAKE=HIGH, PWM=0`, which freewheel-coasts).

---

## 3. Software Strategy (Hybrid Approach)
- **Use Standard ROS Packages:** `rplidar_ros` (LiDAR), `slam_toolbox` (SLAM), `nav2` (`nav2_smac_planner::SmacPlannerHybrid` with `minimum_turning_radius: 0.35`, paired with `RegulatedPurePursuitController` or `MPPIController` for `2 GB` Jetson RAM efficiency rather than unmaintained `teb_local_planner`), `robot_localization` (EKF fusing wheel `/odom` + `MPU6050` `/imu/data`), and `ros2_control` (`ackermann_steering_controller`, configured in [`urdf/config/amr_controllers_humble.yaml`](../urdf/config/amr_controllers_humble.yaml) for **Jetson Nano 2GB / ROS 2 Humble** and [`urdf/config/amr_controllers.yaml`](../urdf/config/amr_controllers.yaml) for **ROS 2 Jazzy+ / Gazebo Harmonic**).
- **Custom Low-Level Glue:** Minimal Pico firmware + `amr_hardware/PicoBridgeSystem` USB-serial bridge node tailored to `LMD18200` Sign/Magnitude control, single-channel `24 CPR` Hall encoders (using RP2040 pulse-period `Δt` µs timing for clean low-speed velocity feedback at `100 Hz`), and converting dual steering commands $(\delta_L, \delta_R)$ into the single centerline angle $\delta_c$ for open-loop `GP14` servo PWM.

---

## 4. Critical Hardware Notes & Gotchas
- **Payload & Rollover Margin (`1.52 kg` Loaded vs. `300 g` Stock Rating):** While the **`2.0 mm` stamped metal Deck 0 plate (`NO. 1`)** easily supports the upper stack (`~915 g` payload, `1.52 kg` total robot mass), the stock plastic steering knuckles, axles, and tires are rated for `300 g` payload, and the whole-system CoM (`(54.85, 0, 76.48) mm` above ground, `75.17 mm` effective half-track) caps static lateral rollover stability at **`0.98 g`** (`v_max = 1.84 m/s` at `R = 0.35 m`). **Cap turning speeds to `≤ 0.8–1.0 m/s`** in `nav2` (`velocity_smoother`, `0.19–0.29 g`) to prevent traction sag and lateral tip-over.
- **3S Battery vs. LMD18200 UVLO:** The `LMD18200` is rated for `12–55 V` ($V_S$). A 3S pack runs `12.6 V` full down to `10.2 V` BMS cutoff, so start transients below `~50%` SoC can trip undervoltage cutout (`~9.5–11 V`). Solder a **`1000 µF / 25 V` low-ESR electrolytic capacitor across `VS–GND`** directly at each `LMD18200` (or upgrade drivers to `4S` LiFePO4 / low-voltage MOSFET H-bridges).
- **Single-Channel Hall Encoders:** Have **no internal pull-up** (add `4.7kΩ–10kΩ` pull-ups to `3.3V` + `INPUT_PULLUP`) and **no quadrature direction**. Because protected dynamic braking forces `DIR = HIGH` in both travel directions, infer encoder sign from a **latched travel-direction state** (`last_travel_dir`, updated only while actively driving `BRAKE == LOW && PWM > 0`) rather than the live `DIR` pin, releasing the latch and zeroing velocity only once pulse-period (`Δt`) confirms near-standstill (`|v| < 0.03 m/s`), and inflate `/odom` twist covariance at `|v| < 0.05 m/s` so rockback pulses do not corrupt EKF fusion.
- **Jetson Power:** Power via USB-C (`J2`, `5V⎓3A`) **or** `J6` 5V pins—**never both simultaneously**.
- **Separate Servo Power:** Always power the `10 kg·cm` steering servo from its own `5V` buck/BEC to prevent brownouts on the Jetson.
