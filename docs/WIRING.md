# Wiring & Pinout Guide (Raspberry Pi Pico + MPU6050)

## 1. Power Distribution (3S 12.6V Li-ion)

```text
3S Li-ion Pack (10.2V - 12.6V, internal BMS, 55x68x20mm flat on NO. 1) -> XT30 Discharge
  ├──► Main Switch (NO. 34 KCD11, no built-in fuse, exo_lower_tub -Y wing) [optional 10A inline fuse]
  │      ├──► Left LM18200 Green Module (VCC, GND on 4-pin 5.08 mm screw terminal; OUT1/OUT2 -> Left RS365)
  │      ├──► Right LM18200 Green Module (VCC, GND on 4-pin 5.08 mm screw terminal; OUT1/OUT2 -> Right RS365)
  │      ├──► 5V Buck Converter #1 (5.10–5.15V / 5A, <30mVpp) ──► Jetson Nano 2GB (USB-C J2)
  │      │                                                          ├──► RPLIDAR A1M8-R5 -> STC-A0317-R01 (Micro-USB -> J10 Lower USB 2.0)
  │      │                                                          ├──► TP-Link Archer T2U Plus AC600 (Direct Plug-In -> J10 Upper USB 2.0)
  │      │                                                          └──► Raspberry Pi Pico (USB J9 / or J6 UART)
  │      └──► 5V Buck Converter #2 (5V / 2-3A) ──► Front Steering Servo (+5V, GND)
```

> **Important:**
> - **Common Ground:** Connect `GND` of the 3S battery, both `LM18200` modules, both 5V buck converters, the steering servo, and the Raspberry Pi Pico together.
> - **3S Battery (`55 × 68 × 20 mm`, Internal BMS, `10 cm` Leads), Charge Jack, `XT30` & Switch:** Keep the factory `10 cm` battery pigtails unextended (`~38 mm` to `NO. 34` at `(65.0, -66.5)`); exit cables from the front-right `-Y` corner (`X ≈ 65–82 mm`). Zip-tie the **female `DC5521` charging jack** underneath the `-Y` wing at `(77.5, -66.5)` / `(88.5, -66.5)` (`Y = -74.0 mm`) for external charging without disassembly, and swap the **male `DC5521` discharge plug to an `XT30` connector** for vibration-proof current handling. Because the pack has an **internal BMS** for over-current protection, confirm its amp rating vs. `LM18200` start spikes (pair with smooth PWM ramping in firmware and the `1000 µF` `LM18200` input caps). Snap `NO. 34` (`KCD11`, which has **no built-in fuse**) into its **`13.75 × 9.0 mm` cutout**, confirm its DC contact rating, and add an optional external **`10 A` inline fuse** on the `XT30` positive lead if desired.
> - **`LM18200` Green Module Dual Terminals & Decoupling:** Each green `59.0 × 34.5 mm` `LM18200` module (`exo_lower_tub` flared wings) uses dual `5.08 mm` 4-pin screw terminal blocks (`VCC / GND / M+ / M-` and logic `PWM / DIR / BRAKE / GND` or `5V` per silkscreen — double-check silkscreen polarity before powering!). Solder a **`1000 µF / 25 V` low-ESR electrolytic capacitor** plus a **`1 µF` ceramic bypass capacitor** across `VCC`/`VS` and `GND` at each driver to suppress 3S start sag and UVLO dropouts, and verify onboard bootstrap caps (`10 nF` between Pins `1–2` and `10–11` of `LMD18200T`).
> - **RPLIDAR Supply Margin (`≥ 4.90 V`):** Set Buck #1 to **`5.10–5.15 V / 5 A` continuous (`< 30 mVpp` ripple)**—within Jetson `J2` (`4.75–5.25 V`) while guaranteeing `≥ 4.90 V` and `≤ 50 mVpp` at RPLIDAR `VCC_5` under `600–700 mA` spin-up across USB cable voltage drop.
> - **Jetson Nano 2GB USB Power & Port Budget (`~1.0 A` Shared):** `J9` (USB 3.0) and `J10` (stacked dual USB 2.0) have a strict ~`1.0 A` peripheral current ceiling. Plug the **TP-Link Archer T2U Plus** directly into **`J10` upper USB 2.0** (antenna tilted 90° vertically behind `exo_lidar_crown`) and drop the **Slamtec `STC-A0317-R01`** Micro-USB cable from its `exo_lidar_crown` cradle through rear slot `(6.0, 0.0)` into **`J10` lower USB 2.0**. If `RPLIDAR A1` spin-up + Wi-Fi TX bursts cause USB brownouts, inject `5 V` directly from Buck #1 into the RPLIDAR or use a Buck #1-powered USB hub. When upgrading later to `RealSense D435i` on `J9` USB 3.0 (4th USB device alongside RPLIDAR, T2U Plus, and Pico), move Pico serial to Jetson `J6` UART or connect low-bandwidth USB peripherals through the powered hub.
> - **Jetson Power:** Power the Jetson Nano 2GB via **USB-C (`J2`)** OR **40-pin header (`J6`)**, **never both at the same time**.
> - **Servo Power:** Never power the steering servo (`500–800 mA`, `10 kg·cm`) from the Pico `3V3` or Jetson pins.
> - **Clean Cable Routing:** Route `PA2.0-6P` encoder harnesses up through the `38 × 16 mm` rear `exo_lower_tub` slot, servo + buck trunk cables through the `9.5 × 24 mm` front `exo_lower_tub` slot, and inter-level USB/power leads through the `11 × 34 mm` `exo_upper_deck` rear trunk slot (`(7.5, 0.0)`).

---

## 2. Raspberry Pi Pico Pinout

| Subsystem | Signal | Pico Pin | GPIO | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Left Motor (`LM18200` #1)** | `PWM` | Pin 4 | `GP2` | Hardware PWM (`20 kHz`, `t_pw ≥ 1 µs`: clamp `(0,2)%→0%`, `(98,100)%→100%`) |
| | `DIR` | Pin 5 | `GP3` | `HIGH` = Forward, `LOW` = Reverse (`≥ 2 µs` guard dead-time) |
| | `BRAKE` | Pin 6 | `GP4` | `LOW` = Drive (`PWM=0%` brakes); `HIGH` + `PWM=HIGH, DIR=HIGH` = Protected Brake; `HIGH` + `PWM=LOW` = Coast |
| **Right Motor (`LM18200` #2)** | `PWM` | Pin 9 | `GP6` | Hardware PWM (`20 kHz`, `t_pw ≥ 1 µs`: clamp `(0,2)%→0%`, `(98,100)%→100%`) |
| | `DIR` | Pin 10 | `GP7` | `HIGH` = Forward, `LOW` = Reverse (`≥ 2 µs` guard dead-time) |
| | `BRAKE` | Pin 11 | `GP8` | `LOW` = Drive (`PWM=0%` brakes); `HIGH` + `PWM=HIGH, DIR=HIGH` = Protected Brake; `HIGH` + `PWM=LOW` = Coast |
| **Left Encoder (`24 CPR`)** | `OUT` | Pin 14 | `GP10` | Add `4.7kΩ–10kΩ` pull-up to `3V3(OUT)` (`NO. 33`) |
| **Right Encoder (`24 CPR`)** | `OUT` | Pin 15 | `GP11` | Add `4.7kΩ–10kΩ` pull-up to `3V3(OUT)` (`NO. 33`) |
| **Steering Servo** | `SIG` | Pin 19 | `GP14` | `50 Hz` PWM (`1000–2000 µs`); power from 5V Buck #2 |
| **MPU6050 (I2C0)** | `SDA` | Pin 21 | `GP16` | `I2C0 SDA` |
| | `SCL` | Pin 22 | `GP17` | `I2C0 SCL` |
| **3.3V Sensor Power** | `VCC` | Pin 36 | `3V3(OUT)` | Powers `MPU6050` + both Hall encoders |
| **Ground** | `GND` | Pin 3, 8, 13, 18, 23, 38 | `GND` | Common ground to `LM18200` logic, encoders, MPU6050, servo |

> **TI LMD18200 Logic Truth Table (`TI_LMD18200_Datasheet.pdf` p. 8 & `AN-694` p. 13):**
> - **Drive (`BRAKE = LOW`)**: `PWM` modulates speed (`DIR` sets direction); `PWM = 0%` already performs **protected high-side dynamic braking** across upper DMOS switches `A1/B1`.
> - **Watchdog / Emergency Brake**: Assert **`BRAKE = HIGH, PWM = HIGH (100%), DIR = HIGH`** (high-side `A1/B1` short with active current limiting; *never* brake with `DIR = LOW`, which shorts un-protected lower switches `A2/B2`).
> - **Freewheel Coast (High-Z)**: **`BRAKE = HIGH, PWM = LOW (0%)`** turns all four DMOS drivers OFF.
>
> **Encoder Pull-Up & Odometry Note:** The `RS365` (`NO. 5`, `PA2.0-6P` Dupont) Hall encoders are single-channel **without internal pull-ups** and without quadrature direction (**`2×` external pull-up resistors `NO. 33` are included in the `NO. 1–34` kit** — verify their resistance with a multimeter for target `4.7kΩ–10kΩ`). Enable `INPUT_PULLUP` in firmware **and** wire the external pull-up resistors from `GP10` → `3V3(OUT)` and `GP11` → `3V3(OUT)` for clean edges near motor noise. Because protected dynamic braking forces `DIR = HIGH` in both travel directions, infer tick sign from a **latched travel-direction state** (updated only while `BRAKE == LOW && PWM > 0`, never from the live `DIR` pin during braking), release the latch and zero velocity only once pulse-period (`Δt`) confirms near-standstill (`|v| < 0.03 m/s`), and inflate `/odom` twist covariance at `|v| < 0.05 m/s` to reject rockback pulses.

---

## 3. Camera (Jetson Nano 2GB MIPI-CSI2 `J5`)

- **Port:** Connect the **Raspberry Pi Camera Module V2 (`IMX219`)** directly to **`J5`** on the Jetson Nano 2GB (`exo_upper_deck`, routing the FFC ribbon under the `camera_v2_mount` `45°` arch and down through `CAM_FFC_SLOT` at `(104.5, 0.0)`).
- **Ribbon Orientation:** Insert the CSI flex cable with the **metal contacts facing toward the center of the Jetson board**.
- **Placement:** Mount at the front camera bay of `exo_upper_deck` (`Z_max = 124.86 mm` for Pi Cam V2 or `120.0 mm` for D435i — `57.6–62.5 mm` below the `Z = 182.5 mm` RPLIDAR `A1M8-R5` scan plane).

---

## 4. Sensor & Servo Orientation Notes (`URDF` Alignment)
- **RPLIDAR A1M8-R5 (`laser_frame`):** Stands flat on its `4×` factory `25.0 mm` black hex M2.5 standoffs atop `exo_lidar_crown` (`Z = 133.5 mm`). Plug the `5264-7` `7-pin` harness into the downward `5267-7A` header through `LIDAR_7PIN_SLOT` (`(51.5, 26.5)`) and connect `+X → -X` into the **`Slamtec STC-A0317-R01`** cradle on the `+Y` rear crown shoulder (`(13.0, +39.2)`), then route a short Micro-USB cable down through rear crown slot `(6.0, 0.0)` into Jetson `J10` lower USB 2.0. Per `SLAMTEC_RPLIDAR_SDK_Manual_v1.0.pdf` Fig. 2-3, raw CW `0°` points out the **round scanner nose** (`+X` forward, `180°` at the motor tail), which `sllidar_ros2`/`rplidar_ros` mirrors CW→CCW; verify forward `angle = 0 rad` in `rviz2` before locking `lidar_yaw`.
- **Steering Servo (`GP14`):** Mount `MG996R` (`NO. 11`) horizontally on `2×` L-brackets (`NO. 13`) bolted to the flat `2 mm` metal base (`NO. 1`), with the plastic horn (`NO. 12`) pointing upward (`+Z`, ahead of `exo_lower_tub` front nose `124.5 mm`) and ball-joint tie rods (`NO. 15`) driving the steering knuckles (`NO. 16`). `PicoBridgeSystem` maps `ackermann_steering_controller` $(\delta_L, \delta_R)$ commands to centerline $\delta_c$ on `GP14` (`±0.373 rad` centerline for `0.35 m` turning radius).
