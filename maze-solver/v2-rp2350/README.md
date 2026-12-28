# Maze Solver Robot — Version 2 (RP2350A Pico 2)

- **Captain:** Jagraj Babbar
- **Category:** Maze Solver (Open Category — TechnoXian 10.0 Zonal)
- **Key Upgrade:** Upgraded MCU from RP2040 to **Raspberry Pi RP2350A (Pico 2)**, dedicated 3D-printed 3-sensor ToF chassis (`Front`, `Left`, `Right` simultaneous wall sensing), and upgraded dual motor driver stage.

## Gallery

<p align="center">
  <img src="images/maze_v2_rp2350a_build.jpg" width="60%" alt="Maze Solver V2 RP2350A with 3x VL53L0X ToF Sensors" />
</p>

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **Raspberry Pi RP2350A (Pico 2)** | 1 | High-speed Cortex-M33 microcontroller (`board = rpipico2`) |
| 2 | **VL53L0X Time-of-Flight (ToF) Sensors** | 3 | Simultaneous Front (`0°`), Left (`45°`/side), and Right (`45°`/side) wall sensing |
| 3 | **MPU6050 IMU** | 1 | Yaw/heading stabilization & gyro-assisted turns |
| 4 | **TB6612FNG / DRV8833 Dual Motor Driver** | 1 | Dual H-bridge control (Activity Report hardware uses `TB6612FNG`; [`code/include/config.h`](code/include/config.h) maps IN1/IN2 PWM+DIR compatible with `DRV8833` / `TB6612FNG`) |
| 5 | **N20 Geared DC Motors (300 RPM w/ Quadrature Encoders)** | 2 | Differential drive + odometry (`131.07 ticks/cm`) |
| 6 | **INA3221 Power Monitor** | 1 | Real-time battery voltage & current telemetry on OLED (`12.6 V` full / `10.5 V` low) |
| 7 | **0.96" SSD1306 OLED Display (I2C, 0x3C)** | 1 | Menu, battery readout & sensor distances |
| 8 | **Tactile Push Buttons** | 3–4 | `Start/Up`, `Select/OK`, `Stop/Back/Calibrate` |
| 9 | **DC-DC Buck Converter** | 1 | Voltage regulation for RP2350A, ToF & OLED |
| 10 | **12 V Li-Po Battery** | 1 | Primary power source |

## Connections & Pinout

### Wiring Topology

```mermaid
flowchart LR
  BAT["12V Li-Po"] --> INA["INA3221 Power Monitor"]
  INA --> BUCK["Buck Converter"]
  INA --> DRV["TB6612FNG / DRV8833 Driver"]
  BUCK --> MCU["RP2350A (Pico 2)"]
  MCU -- "GP4 SDA / GP5 SCL" --> BUS["I2C Bus: OLED 0x3C + MPU6050 + INA3221 + 3x VL53L0X"]
  MCU -- "GP10 / GP11 / GP12 (XSHUT)" --> TOF["Left 45° / Front / Right 45° VL53L0X"]
  MCU -- "GP14/15 (L), GP16/17 (R)" --> DRV
  DRV --> MOT["2x N20 300RPM Encoder Motors"]
  MOT -- "GP2/3 (L), GP6/7 (R)" --> MCU
  BTN["Buttons (GP20 / GP21 / GP22 -> GND)"] --> MCU
```

### Pin Table ([`code/include/config.h`](code/include/config.h))

| Subsystem | Signal | RP2350 GPIO | Notes |
|---|---|---|---|
| **Shared I2C Bus** | `SDA / SCL` | `GP4 / GP5` | OLED (`0x3C`), MPU6050, INA3221, 3× VL53L0X |
| **VL53L0X XSHUT** | `LEFT_45 / FRONT / RIGHT_45` | `GP10 / GP11 / GP12` | Left/Right projected via $\cos(45^\circ) \approx 0.7071$ |
| **Motors** | `LEFT IN1 / IN2` | `GP14 / GP15` | PWM + DIR |
| | `RIGHT IN1 / IN2` | `GP16 / GP17` | PWM + DIR |
| **Encoders** | `LEFT A / B` | `GP2 / GP3` | Single-edge interrupt ISR for reduced CPU load |
| | `RIGHT A / B` | `GP6 / GP7` | `TICKS_PER_CM = 131.07f` |
| **Buttons (to GND)** | `B1 / B2 / B3` | `GP20 / GP21 / GP22` | `Start/Up`, `Select/OK`, `Stop/Back/Calibrate` |

## Firmware Architecture & Built-In Test Modes ([`code/`](code/))

- **Build Configuration:** [`code/platformio.ini`](code/platformio.ini) (`pio run -e rp2350`)
- **Modules:**
  - Pathfinding: [`src/floodfill.c`](code/src/floodfill.c), [`src/maze.cpp`](code/src/maze.cpp)
  - Sensing & Trigonometry: [`src/tof_sensor.cpp`](code/src/tof_sensor.cpp), [`src/imu.cpp`](code/src/imu.cpp), [`src/ir_sensor.c`](code/src/ir_sensor.c), [`src/power.cpp`](code/src/power.cpp)
  - Motion & PID: [`src/motion.c`](code/src/motion.c), [`src/motion_controller.cpp`](code/src/motion_controller.cpp), [`src/pid.c`](code/src/pid.c), [`src/motor.c`](code/src/motor.c), [`src/encoder.c`](code/src/encoder.c)
- **Built-In Test / Calibration Modes (`src/main.cpp`):**
  - `[B1]` **Start Maze Solver** (`STATE_SOLVER`): Runs flood-fill exploration and shortest-path replay.
  - `[B2]` **Run Diagnostics** (`STATE_DIAGNOSTICS`): Streams sensor & system checks over OLED/Serial.
  - `[B3]` **Calibrate 18 cm** (`STATE_CALIBRATION`): Drives one cell (`18 cm`) to measure empirical `TICKS_PER_CM`.

## Mechanical & CAD Design

- **3D Chassis:** [`../cad/mazev3.f3z`](../cad/mazev3.f3z) & [`../cad/nes_base_recovered.f3d`](../cad/nes_base_recovered.f3d) — white 3D-printed lower platform with dedicated front and side pockets for the 3× `VL53L0X-XV2` modules and upper deck standoffs.
