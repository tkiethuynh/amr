# Wiring & Pinout Guide (Raspberry Pi Pico + MPU6050)

## 1. Power Distribution (3S 12.6V Li-ion)

```text
3S Li-ion Pack (10.2V - 12.6V)
  ├──► Main Switch + Fuse (10A)
  │      ├──► Left LMD18200 (VS, GND)
  │      ├──► Right LMD18200 (VS, GND)
  │      ├──► 5V Buck Converter #1 (5V / 3-5A) ──► Jetson Nano 2GB (USB-C J2) ──► RPLIDAR A1 (USB)
  │      │                                                                  └──► Raspberry Pi Pico (USB)
  │      └──► 5V Buck Converter #2 (5V / 2-3A) ──► Front Steering Servo (+5V, GND)
```

> **Important:**
> - **Common Ground:** Connect `GND` of the 3S battery, both LMD18200s, both 5V buck converters, the steering servo, and the Raspberry Pi Pico together.
> - **LMD18200 Bulk Decoupling:** Add a **`1000 µF / 25 V` low-ESR electrolytic capacitor** across `VS` and `GND` at each `LMD18200` terminal block to suppress 3S voltage sag and prevent UVLO dropouts during motor start transients.
> - **Jetson Power:** Power the Jetson Nano 2GB via **USB-C (`J2`)** OR **40-pin header (`J6`)**, **never both at the same time**.
> - **Servo Power:** Never power the steering servo (`500–800 mA`, `10 kg·cm`) from the Pico `3V3` or Jetson pins.

---

## 2. Raspberry Pi Pico Pinout

| Subsystem | Signal | Pico Pin | GPIO | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Left Motor (LMD18200 #1)** | `PWM` | Pin 4 | `GP2` | Hardware PWM (`20 kHz`) |
| | `DIR` | Pin 5 | `GP3` | `HIGH` = Forward, `LOW` = Reverse |
| | `BRAKE` | Pin 6 | `GP4` | `LOW` = Run, `HIGH` = Brake |
| **Right Motor (LMD18200 #2)** | `PWM` | Pin 9 | `GP6` | Hardware PWM (`20 kHz`) |
| | `DIR` | Pin 10 | `GP7` | `HIGH` = Forward, `LOW` = Reverse |
| | `BRAKE` | Pin 11 | `GP8` | `LOW` = Run, `HIGH` = Brake |
| **Left Encoder (`24 CPR`)** | `OUT` | Pin 14 | `GP10` | Add `4.7kΩ–10kΩ` pull-up to `3V3(OUT)` |
| **Right Encoder (`24 CPR`)** | `OUT` | Pin 15 | `GP11` | Add `4.7kΩ–10kΩ` pull-up to `3V3(OUT)` |
| **Steering Servo** | `SIG` | Pin 19 | `GP14` | `50 Hz` PWM (`1000–2000 µs`); power from 5V Buck #2 |
| **MPU6050 (I2C0)** | `SDA` | Pin 21 | `GP16` | `I2C0 SDA` |
| | `SCL` | Pin 22 | `GP17` | `I2C0 SCL` |
| **3.3V Sensor Power** | `VCC` | Pin 36 | `3V3(OUT)` | Powers `MPU6050` + both Hall encoders |
| **Ground** | `GND` | Pin 3, 8, 13, 18, 23, 38 | `GND` | Common ground to LMD18200 logic, encoders, MPU6050, servo |

> **Encoder Pull-Up & Odometry Note:** The chassis Hall encoders are single-channel **without internal pull-ups** and without quadrature direction. Enable `INPUT_PULLUP` in firmware **and** add a `4.7kΩ–10kΩ` resistor from `GP10` → `3V3(OUT)` and `GP11` → `3V3(OUT)` for clean edges near motor noise; gate/zero wheel velocity while `BRAKE` is active and inflate `/odom` twist covariance at `|v| < 0.05 m/s` to reject rockback pulses.

---

## 3. Camera (Jetson Nano 2GB MIPI-CSI2 `J5`)

- **Port:** Connect the **Raspberry Pi Camera Module V2 (`IMX219`)** directly to **`J5`** on the Jetson Nano 2GB (Deck 2).
- **Ribbon Orientation:** Insert the CSI flex cable with the **metal contacts facing toward the center of the Jetson board**.
- **Placement:** Mount the camera at the front edge of Deck 2 **below** the RPLIDAR A1 scan plane so it does not block the 360° laser scan, and route the ribbon cable away from Deck 1 motor wires.

---

## 4. Sensor & Servo Orientation Notes (`URDF` Alignment)
- **RPLIDAR A1M8 (`laser_frame`):** Per `SLAMTEC_RPLIDAR_A1M8_Datasheet_v2.4.pdf`, `0°` points along the belted motor housing side; mount with the `0°` mark facing `+X` forward, or pass `lidar_yaw:=3.14159265` to `urdf/amr_base.urdf.xacro` if rotated `180°` for USB cable clearance.
- **Steering Servo (`GP14`):** Mount horizontally in the Deck 0 cradle with output spline pointing `+X` (`Y = +10.25 mm`) and cable exiting toward `-Y` (`94.5, -23.5` wire slot). `PicoBridgeSystem` maps `ackermann_steering_controller` $(\delta_L, \delta_R)$ commands to centerline $\delta_c$ on `GP14` (`±0.373 rad` centerline for `0.35 m` turning radius).

