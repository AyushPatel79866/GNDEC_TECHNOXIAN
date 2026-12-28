# Micro-Mouse (RP2350)

Autonomous maze-solving micromouse using **flood-fill** pathfinding, PID motion with encoder feedback, and ToF wall sensing.

## MCU

| Item | Value |
|------|-------|
| Board | **RP2350** — Raspberry Pi Pico 2 (`board = rpipico2`) |
| Framework | Arduino (earlephilhower core) |
| Build | `platformio run -e rp2350` |

**Libraries:** MPU6050_light, Adafruit INA3221, Adafruit SSD1306 + GFX, VL53L0X (Pololu)

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| VL53L0X Time-of-Flight | **3** | Left 45°, front 0°, right 45° (XSHUT-addressed) |
| MPU6050 IMU | 1 | Yaw / heading (I2C) |
| Quadrature encoders | **2** | Left + right wheel (4-wire each) |
| INA3221 power monitor | 1 | Battery voltage / current |
| SSD1306 OLED 128×64 | 1 | Status display (I2C) |
| Push buttons | **3** | Start / Select / Stop |

Motors: **DRV8833** dual H-bridge, N20 300 RPM gearmotors with encoders.

## Wiring (RP2350 / Pico 2)

### Shared I2C bus (OLED + MPU6050 + 3× VL53L0X)

| Signal | GPIO |
|--------|------|
| SDA | 4 |
| SCL | 5 |

### ToF sensors (XSHUT select)

| Sensor | XSHUT GPIO |
|--------|------------|
| Left 45° | 10 |
| Front | 11 |
| Right 45° | 12 |

### Motors (DRV8833)

| Motor | IN1 (PWM) | IN2 (DIR) |
|-------|-----------|-----------|
| Left (Ain) | 14 | 15 |
| Right (Bin) | 16 | 17 |

### Encoders

| Encoder | A | B |
|---------|---|---|
| Left | GPIO 2 | GPIO 3 |
| Right | GPIO 6 | GPIO 7 |

### Buttons (to GND)

| Button | GPIO | Function |
|--------|------|----------|
| BTN1 | 20 | Start / Up / Mode |
| BTN2 | 21 | Select / OK |
| BTN3 | 22 | Stop / Back / Calibrate |

## Features

- Flood-fill maze solving (16×16 maze, 18 cm cells)
- PID straight-line motion + gyro heading, encoder odometry
- Wall detection via 3× ToF with 45° geometry projection
- OLED status, button UI, battery monitoring (full 12.6 V / low 10.5 V)

## Calibration

1. Drive forward exactly 18 cm (`move_forward_cm(18)`)
2. Record encoder ticks → `TICKS_PER_CM = avg_ticks / 18.0`
3. Update `TICKS_PER_CM` in `include/config.h`
