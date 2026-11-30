# AMR System Architecture & Redesign Plan

## 1. Mechanical Configuration (v2 Low-Profile Sculpted Exo-Cage on Stock `2 mm` Metal Base)
Built on the complete stock Taobao Ackermann frame-and-motors kit (**`NO. 1` to `NO. 34`**, `251 × 182 × 65 mm`, `605 g`, calibrated against the user's 2D CAD drawings), replacing the `204 mm` 4-tier standoff stack and stock acrylic `NO. 2` plate with a **Low-Profile Sculpted Open Exo-Cage** sized for a **Bambu Lab A1 mini (`180 × 180 × 180 mm`)** PETG print bed (`180.5 mm` overall turret height with `RPLIDAR A1M8-R5` factory legs, `-23.5 mm` lower than v1):

- **Level 0 (Stock `2.0 mm` Flat Metal Base — `NO. 1`, [`docs/chassis/README.md`](chassis/README.md)):**
  - Stock **`2.0 mm` flat stamped metal plate (`NO. 1`)** (`Z = 19.0–21.0 mm`, holes only, zero drilling of steel; see [`cad/src/stock_chassis.py`](../cad/src/stock_chassis.py) & [`cad/README.md`](../cad/README.md))
  - Dual rear `RS365` DC geared motors (`NO. 5`, `6–14.4 V`, `1:4.5` gearbox, `54T` gears `NO. 7`, `0.5 A` rated, `3000 RPM @ 12 V`, `1.6 m/s` ref, `PA2.0-6P` Dupont harnesses) on `NO. 6` brackets (`3.0 mm` mounting flanges)
  - Dual single-channel Hall encoders (`3.3–5 V`, `24 CPR` motor shaft = `108 counts/wheel rev`, `~1.89 mm/tick` on `65 mm` wheels `NO. 3`; **`2×` `NO. 33` pull-up resistors included in kit** — verify resistance with a multimeter)
  - Front Ackermann steering (`MG996R` servo `NO. 11`, `4.5–6 V`, `500–800 mA`, `10 kg·cm`) mounted horizontally on `2×` L-brackets (`NO. 13`) bolted to `NO. 1` with upward (`+Z`) plastic horn (`NO. 12` at `X = 128.0 mm`), **`2× NO. 14` sector arms on `NO. 22` brass standoffs**, ball-joint tie rods (`NO. 15`, short + long), `NO. 16` knuckles, and `NO. 4` foam bumper
  - 3S 18650 Li-ion pack (`10.2–12.6 V`, `2.6 Ah`, `40 A` BMS) seated flat on `NO. 1` (`X ∈ [26.5, 82.5]`)
- **Level 1 (`exo_lower_tub` — `155.0 × 149.0 × 33.0 mm` PETG Tub, `Z = 51.0–84.0 mm`):**
  - Replaces stock acrylic plate `NO. 2`; mounts atop `4×` printable `27.0 mm` spacers ([`exo_rear_spacer_27mm.stl`](../cad/stl/exo_rear_spacer_27mm.stl)) over `NO. 6` motor bracket ears + `6×` stock `30.0 mm` brass standoffs (`NO. 23`) on bare `NO. 1` holes
  - Flared mid-body wings (`±74.5 mm`, clear of rear and full-lock steered front tires) carry **`2×` green `LM18200` (`TI LMD18200T`) motor drivers** (`59.0 × 34.5 mm` PCB with dual 4-pin `5.08 mm` screw terminals & 7-fin heatsink on `45°` diagonal M3 corner slots and `3.5 mm` standoffs)
  - Integrates the **`NO. 34` `KCD11` mini rocker switch (`13.75 × 9.0 mm` cutout at `(65.0, -66.5)`)** + external inline `10 A` fuse, **`Raspberry Pi Pico` (`(-15.5, 0.0)`, `4× M2`)**, **`MPU6050` (`(77.0, 0.0)`, `2× M3`, `I2C0`)**, **`Buck #1` (`5.10–5.15V / 5A`, `<30 mVpp`)**, and **`Buck #2` (`5V / 2–3A` Servo)** along the center spine, framed by **`4×` integral `30.0 mm` `45°`-buttressed exo-pillars**
- **Level 2 (`exo_upper_deck` — `149.0 × 121.0 × 38.5 mm` Compact Compute/Sensor Deck, `Z = 84.0–122.5 mm`, [`cad/src/exo_chassis.py`](../cad/src/exo_chassis.py)):**
  - Compact rover deck aligned rear-flush with `exo_lidar_crown` (`X_min = -10.0 mm`, exposing the `Raspberry Pi Pico` at `X ∈ [-26.0, -5.0 mm]` from above for `BOOTSEL`/USB access), mounting `NVIDIA Jetson Nano 2GB` (`80 × 100 × 29 mm` on `4 mm` M2.5 standoffs, `X ∈ [18.0, 98.0 mm]`, heatsink top `Z = 119.5 mm`) over dual cooling vents, with `4× 35.5 mm` open exo-roof pillars (`(4.0, ±55.5)` & `(95.0, ±55.5)`) leaving wide open side windows for `J5` MIPI-CSI2 (`+Y`) and `J6` 40-pin GPIO (`-Y`)
  - **Direct Plug-In Wi-Fi (`TP-Link Archer T2U Plus AC600`, `Realtek RTL8821AU`, `57.8 × 18.0 × 173.4 mm`)**: Plugged directly into Jetson `J10` upper USB 2.0 (`Y = +8.0 mm`, `Z = 103.0 mm`; leaves `J9` USB 3.0 free and uses `~1 A` shared `J9`/`J10` USB power budget; install `morrownr/8821au-20210708` DKMS driver on JetPack 4.x) pointing rearward (`-X`) with its `5 dBi` whip tilted `90°` vertically (`+Z`) at `X = -22.5 mm` (`7.50 mm` behind `exo_lidar_crown`, `5.0 mm` inside `-32.5 mm` rear tires, tip `Z = 270.4 mm`, `~6.4°` rear LiDAR shadow). When adding a 4th USB device later (`RealSense D435i` on `J9`), move Pico to `J6` UART or add a Buck #1-powered hub.
  - **Universal Forward Camera Nose (Same `exo_upper_deck` for Today & Later)**:
    - **Current (`Pi Camera V2`)**: `IMX219` (`25 × 23.86 mm`) mounted on `3.0 mm` M2 standoffs via [`camera_v2_mount.stl`](../cad/stl/camera_v2_mount.stl) (`45°` support-free CSI ribbon arch, lens top `57.64 mm` below LiDAR scan plane)
    - **Future Upgrade (`Intel RealSense D435i`)**: Unbolt V2 bracket, secure `D435i` (`90 × 25 × 25 mm`, `+Y` USB-C clear of roof pillars) via `1/4"-20` bottom screw + [`realsense_d435i_mount.stl`](../cad/stl/realsense_d435i_mount.stl) (`M3 × 5 mm` screws — max `3.0 mm` rear thread depth, `62.50 mm` below LiDAR scan plane) with **no `exo_upper_deck` reprinting**
- **Level 3 (`exo_lidar_crown` — `114.0 × 120.0 × 8.0 mm`, `48.9 g` Cyber-Orange Insulating Bridge, `Z = 122.5–125.5 mm` floor):**
  - Open-frame `SLAMTEC RPLIDAR A1M8-R5` (`96.74 × 70.28 × 55.0 mm` teardrop: `Ø70 mm` dual-window drum, exposed pulley & O-ring belt, smooth teardrop platform, brushed silver motor + black `RoboPeak` motor disc PCB, and full-width black bottom PCB with downward `7-pin 5267-7A` header) stands on its **`4×` factory `25.0 mm` black hex M2.5 standoffs** directly atop the flat `Z = 125.5 mm` crown, with the `7-pin` header dropping cleanly into `LIDAR_7PIN_SLOT` (`(51.5, 26.5)`, `28.0 × 12.0 mm`, clear of Jetson heatsink `Y ≤ +20.0 mm`), putting the 360° laser scan plane at **`Z = 174.5 mm`** and overall turret top at **`Z = 180.5 mm`**.
  - **Integrated `Slamtec STC-A0317-R01` Cradle (`(11.0, +38.5)`):** Cradles the `32.0 × 18.0 × 1.6 mm` `CP2102N` USB-to-UART adapter (`Z_pcb = 127.0 mm`, `41.70 mm` below scan plane, outboard of the smooth `A1M8-R5` bottom PCB and `8.20 mm` behind `LIDAR_7PIN_SLOT`) on `4× 1.5 mm` standoff rails between `4×` support-free corner L-walls (`5.0 mm` tall) with twin zip-tie slots (`(11.0, 27.9)` / `(11.0, 49.1)`). Its `7-pin 1.25 mm` socket faces `+X` toward `LIDAR_7PIN_SLOT` while its `Micro-USB` faces `-X` directly above rear slot `(6.0, 0.0)` to drop cleanly into Jetson `J10` lower USB 2.0.

---

## 2. Compute & Control Split

| Layer | Hardware | Responsibilities |
| :--- | :--- | :--- |
| **High-Level Brain** | **Jetson Nano 2GB** | `RPLIDAR A1` (`rplidar_ros`), MIPI-CSI2 Camera (`nvarguscamerasrc`), SLAM (`slam_toolbox` / `gmapping`), Navigation (`nav2` / `SmacPlannerHybrid`), `/cmd_vel` & `/odom` fusion |
| **Real-Time MCU** | **Raspberry Pi Pico** | `2×` hardware PWM (`20 kHz`) for `LM18200`, `1×` `50 Hz` PWM for steering servo, `2×` ISR encoder counters, `MPU6050` I2C polling (`100–200 Hz`), PID speed loop, `500 ms` serial safety watchdog |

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
- **Lower CoM & Lateral Stability (`180.5 mm` Exo-Cage vs `204 mm` v1 Stack):** Dropping the LiDAR scan plane by `19.5 mm` (`194 → 174.5 mm`) and consolidating heavy PCBs (`LM18200`, `Bucks`, `Pico`) onto `exo_lower_tub` (`Z = 51–54 mm`) significantly lowers whole-robot CoM compared to the v1 4-tier tower. Because the stock plastic steering knuckles, axles, and tires are still rated for `300 g` stock payload, **cap turning speeds to `≤ 0.8–1.0 m/s`** in `nav2` (`velocity_smoother`) to preserve tire traction and steering linkage longevity.
- **3S Battery vs. `LMD18200` UVLO:** The `LMD18200` is rated for `12–55 V` ($V_S$). A 3S pack runs `12.6 V` full down to `10.2 V` BMS cutoff, so start transients below `~50%` SoC can trip undervoltage cutout (`~9.5–11 V`). Solder a **`1000 µF / 25 V` low-ESR electrolytic capacitor + `1 µF` ceramic bypass** across `VS–GND` at each `LM18200` terminal block.
- **Single-Channel Hall Encoders:** Have **no internal pull-up** (add `4.7kΩ–10kΩ` pull-ups to `3.3V` + `INPUT_PULLUP`) and **no quadrature direction**. Because protected dynamic braking forces `DIR = HIGH` in both travel directions, infer encoder sign from a **latched travel-direction state** (`last_travel_dir`, updated only while actively driving `BRAKE == LOW && PWM > 0`) rather than the live `DIR` pin, releasing the latch and zeroing velocity only once pulse-period (`Δt`) confirms near-standstill (`|v| < 0.03 m/s`), and inflate `/odom` twist covariance at `|v| < 0.05 m/s` so rockback pulses do not corrupt EKF fusion.
- **Jetson Power:** Power via USB-C (`J2`, `5V⎓3A`) **or** `J6` 5V pins—**never both simultaneously**.
- **Separate Servo Power:** Always power the `10 kg·cm` steering servo from its own `5V` buck/BEC (`Buck #2`) to prevent brownouts on the Jetson.
