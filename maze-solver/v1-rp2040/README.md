# Maze Solver Robot — Version 1 (RP2040 Pico)

- **Captain:** Sifti Grover
- **Category:** Maze Solver (Open Category — TechnoXian 10.0 Zonal)
- **Rules Target:** `16 × 16` maze, `250 mm` cells (`CELL_SIZE_MM = 250`), 4-cell center goal, random start corner support (`SW`, `SE`, `NE`, `NW`) selectable via on-robot OLED menu without reflashing.

## Gallery

<p align="center">
  <img src="images/maze_v1_rp2040_build.jpg" width="32%" alt="Maze Solver V1 RP2040 Hardware" />
  <img src="images/maze_v1_debugging_laptop.jpg" width="32%" alt="Bench and Venue Debugging" />
  <img src="images/maze_v1_maze_track_test.jpg" width="32%" alt="Maze Solver V1 Running in Track" />
</p>

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **Raspberry Pi RP2040 (Pico / 16 MB USB-C)** | 1 | Main dual-core controller |
| 2 | **VL53L0X / VL53L1X Time-of-Flight (ToF) Sensors** | 1–3 | Front, Left & Right wall detection (XSHUT-addressed `0x30 / 0x31 / 0x32`; V1 started with single front ToF and scaled to 3× ToF) |
| 3 | **MPU6050 / MPU6500 IMU** | 1 | Yaw rate gyro Z (`0x68` raw I2C) for straight PID & 90°/180° turns |
| 4 | **A4950 Dual Motor Driver Module** | 1 | Bidirectional PWM drive + active brake |
| 5 | **N20 Geared DC Motors with Quadrature Encoders** | 2 | Differential drive + odometry (`9.45 ticks/mm`, `2363 ticks/cell`) |
| 6 | **0.96" SSD1306 OLED Display (I2C, 0x3C)** | 1 | Runtime menu, start corner, maze size & diagnostics |
| 7 | **Tactile Push Buttons** | 2–4 | Menu navigation & calibration (`GP16`, `GP17` in competition build) |
| 8 | **DC-DC Buck Converter** | 1 | Regulated 5 V / 3.3 V logic rail |
| 9 | **12 V Li-Po Battery (XT60)** | 1 | Primary power supply |

## Connections & Pinout

### Wiring Topology

```mermaid
flowchart LR
  BAT["12V Li-Po (XT60)"] --> BUCK["Buck Converter"]
  BAT --> A4950["A4950 Dual Motor Driver"]
  BUCK --> PICO["RP2040 Pico"]
  PICO -- "GP4 SDA / GP5 SCL" --> I2C["Shared I2C Bus: OLED 0x3C + MPU6050/6500 0x68 + 3x ToF (0x30/31/32)"]
  PICO -- "GP6 / GP7 / GP8 (XSHUT)" --> TOF["Front / Left / Right VL53L0X"]
  PICO -- "GP2/3 (L), GP10/11 (R)" --> A4950
  A4950 --> MOT["2x N20 Encoder Motors"]
  MOT -- "GP12/13 (L), GP14/15 (R)" --> PICO
  PICO -- "GP16 / GP17" --> BTN["UI Push Buttons"]
```

### Pin Table ([`code/include/config.h`](code/include/config.h))

| Subsystem | Signal | RP2040 GPIO | Notes |
|---|---|---|---|
| **Shared I2C Bus** | `SDA / SCL` | `GP4 / GP5` | OLED (`0x3C`), IMU (`0x68`), ToF (`0x30..0x32`) |
| **ToF XSHUT Select** | `FRONT / LEFT / RIGHT` | `GP6 / GP7 / GP8` | Sequential boot addressing |
| **Motors (A4950)** | `LEFT IN1 / IN2` | `GP2 / GP3` | PWM-only (`analogWrite(0..255)`, brake = `255/255`) |
| | `RIGHT IN1 / IN2` | `GP10 / GP11` | `RIGHT_MOTOR_INVERT = 1` |
| **Encoders** | `LEFT C1 / C2` | `GP12 / GP13` | `LEFT_ENC_INVERT = 1` |
| | `RIGHT C1 / C2` | `GP14 / GP15` | `9.45 ticks/mm` |
| **IMU & UI** | `MPU INT` | `GP9` | Raw I2C supports both MPU6050 (`0x68`) and MPU6500 (`0x70`) |
| | `BTN_1 / BTN_2` | `GP16 / GP17` | Tap/hold navigation & auto-calibrate trigger |

> **Why raw I2C for IMU?** `src/motion.cpp` reads registers `0x1A/0x1B/0x47/0x6B` directly over `Wire` instead of `Adafruit_MPU6050`, because `Adafruit_MPU6050` rejects MPU6500 modules (`WHO_AM_I = 0x70`) that share identical gyro Z registers.

## Code, Test Models & Bench Harnesses ([`code/`](code/))

All firmware builds are managed via [`code/platformio.ini`](code/platformio.ini):

| Environment / Target | Source File(s) | Purpose (Test Models) |
|---|---|---|
| `pio run -e pico` | [`src/main.cpp`](code/src/main.cpp), [`src/flood.cpp`](code/src/flood.cpp) | Full competition firmware: self-calibrating `250 mm` flood-fill solver + speed run + OLED UI |
| `pio run -e phase1_test` | [`src/test_phase1.cpp`](code/src/test_phase1.cpp) | **Phase 1 Test Model:** Individual L/R motor spin, raw encoder pin check, floor straightness & `TICKS_PER_MM` calibration |
| `pio run -e phase2_test` | [`src/test_phase2.cpp`](code/src/test_phase2.cpp) | **Phase 2 Test Model:** 1/2/3/4-cell straight PID tuning, live yaw monitor, in-place 90°/180° gyro turns |
| `pio run -e tof_test` | [`src/test_tof.cpp`](code/src/test_tof.cpp) | **ToF Test Model:** Simultaneous 3-sensor distance stream + wall threshold calibration (no motors) |
| `pio run -e phase5_test` | [`src/test_phase5.cpp`](code/src/test_phase5.cpp) | **Phase 5 Test Model:** Standalone OLED + 2-button menu & runtime settings editor |
| **Host Maze Simulator** | [`host_test/sim.cpp`](code/host_test/sim.cpp) | **Software Test Model:** Compiles natively with `g++ -std=c++17` (stubbing `Arduino.h`) to verify flood-fill exploration & crash/desync counts across simulated mazes |
