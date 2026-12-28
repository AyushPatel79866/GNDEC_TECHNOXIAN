# MicroMouse-MazeSolver (RP2040)

Competition maze solver (TechnoXian rules: 16×16 grid, 25 cm cells) for the **Raspberry Pi Pico**, with phased bench-test builds.

## MCU

| Item | Value |
|------|-------|
| Board | **RP2040** — Raspberry Pi Pico (`board = pico`) |
| Framework | Arduino |
| Build | `platformio run -e pico` (see envs below) |

**Libraries:** Adafruit VL53L0X, Pololu VL53L1X, Adafruit SSD1306 + GFX

### Build environments

| Env | Purpose |
|-----|---------|
| `pico` | Full firmware (brain + body) |
| `phase1_test` | Motor + encoder bench test |
| `phase2_test` | Straight PID + gyro turns |
| `tof_test` | ToF sensor test + wall calibration |
| `phase5_test` | On-robot button/OLED menu |

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| VL53L0X / VL53L1X Time-of-Flight | **3** | Front, left, right (XSHUT-addressed) |
| MPU6050 / MPU6500 IMU | 1 | Yaw via raw I2C gyro Z (addr 0x68) |
| Quadrature encoders | **2** | Left + right wheel |
| SSD1306 OLED 128×64 | 1 | Menu / status (I2C) |
| Push buttons | **2** | UI navigation |

## Wiring (RP2040 / Pico)

### Shared I2C bus (OLED + IMU + ToF)

| Signal | GPIO |
|--------|------|
| SDA | 4 |
| SCL | 5 |

### ToF sensors (XSHUT select)

| Sensor | XSHUT GPIO |
|--------|------------|
| Front | 6 |
| Left | 7 |
| Right | 8 |

### Motors (IN1/IN2 pair per motor)

| Motor | IN1 | IN2 |
|-------|-----|-----|
| Left | 2 | 3 |
| Right | 10 | 11 |

### Encoders

| Encoder | C1 | C2 |
|---------|----|----|
| Left | GPIO 12 | GPIO 13 |
| Right | GPIO 14 | GPIO 15 |

### IMU & buttons

| Signal | GPIO |
|--------|------|
| MPU INT | 9 |
| BTN 1 | 16 |
| BTN 2 | 17 |

## Features

- Flood-fill exploration + shortest-path replay (random start corner ready)
- Gyro-based in-place turns with PID; encoder fallback if IMU missing
- Auto wall-threshold calibration from the real maze
- Robot constants: width 72 mm, front sensor offset 16 mm, 9.45 ticks/mm

## Configuration

All pins and competition tunables live in [`include/config.h`](include/config.h).
