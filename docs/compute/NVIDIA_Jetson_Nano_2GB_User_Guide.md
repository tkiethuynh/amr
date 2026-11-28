# NVIDIA Jetson Nano 2GB Developer Kit — Hardware Reference

Source: [NVIDIA Jetson Nano 2GB Developer Kit User Guide](https://developer.nvidia.com/embedded/learn/jetson-nano-2gb-devkit-user-guide)

- **Module**: `P3448-0003`
- **Carrier Board**: `P3542-0000`
- **Power Input**:
  - **USB-C (`J2`)**: `5V ± 5%, 3A` (shuts down if voltage drops below `4.25V`).
  - **40-Pin Header (`J6`)**: Two `+5V` pins supporting `2.5A` each. **Do not power via `J6` and USB-C at the same time.**
  - **Micro-USB (`J13`)**: Cannot be used to power the board (Device/Recovery mode only).
- **Power Modes**: `10W` (default) and `5W` (low-power).

## Carrier Board Headers

| Header | Description |
| :--- | :--- |
| `J1` | SO-DIMM connector for Jetson module |
| `J2` | USB Type-C power input (`5V⎓3A`) |
| `J3` | Gigabit Ethernet (`RJ45`) |
| `J4` | HDMI output |
| `J5` | MIPI-CSI2 camera connector |
| `J6` | 40-pin expansion header (`3.3V` logic levels; `2x I2C` with `2.2kΩ` pull-ups to `3.3V`, `UART`, `2x SPI`, `I2S`, `GPIOs` via TI `TXB0108RGYR` level shifters) |
| `J7` | 4-pin `5V` PWM fan header (`1: GND`, `2: +5V`, `3: TACH`, `4: PWM`) |
| `J9` | USB 3.0 Type-A (`1A` total power delivery) |
| `J10` | Dual stacked USB 2.0 Type-A (Host mode) |
| `J11` / `J12` | Button headers (Power LED, `UART2`, Reset, Force Recovery, Power Button, Auto-Power-On disable) |
| `J13` | Micro-USB 2.0 (Recovery / Device mode) |
