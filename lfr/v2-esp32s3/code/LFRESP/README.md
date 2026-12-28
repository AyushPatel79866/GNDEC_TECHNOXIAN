# LFRESP — 16-Channel Line Follower (ESP32-S3)

Phone-free line follower with a **16-channel IR array** in a wide bar layout (4 diagonal edges + 8 straight middle), on-device OLED menu, and optional WiFi dashboard.

## MCU

| Item | Value |
|------|-------|
| Board | **ESP32-S3** Dev Module |
| Framework | Arduino (ESP32 core 3.x) |
| File | `LFRESP.ino` |

**Libraries:** ESPAsyncWebServer + AsyncTCP, ESP32Servo, Adafruit SSD1306, Adafruit GFX

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| IR line sensors (analog) | **16** | MUX ch 0–15: 4 left-edge (diagonal) + 8 middle + 4 right-edge (diagonal) |
| CD74HC4067 multiplexer | 1 | SIG → 1 ADC pin, EN → GND |
| SSD1306 OLED 128×64 | 1 | Menu + live sensor view (I2C) |
| Push buttons | 4 | UP / DOWN / SELECT / BACK |
| Fan (optional) | 1 | GPIO 14 |
| Servo (optional) | 1 | GPIO 21 |

## Wiring (ESP32-S3)

### Line sensor mux

| MUX pin | GPIO |
|---------|------|
| S0 | 10 |
| S1 | 11 |
| S2 | 12 |
| S3 | 13 |
| SIG / COM | 1 (ADC1) |
| EN | GND |

### Motors (dual A4950, PWM 20 kHz)

| Signal | GPIO |
|--------|------|
| Left AIN1 / AIN2 | 4 / 5 |
| Right BIN1 / BIN2 | 6 / 7 |

### OLED (SSD1306, 0x3C)

| Signal | GPIO |
|--------|------|
| SDA | 8 |
| SCL | 9 |

### Buttons (active LOW)

| Button | Function | GPIO |
|--------|----------|------|
| BTN1 | UP | 15 |
| BTN2 | DOWN | 16 |
| BTN3 | SELECT / EDIT | 17 |
| BTN4 | BACK / STOP | 18 |

**Optional:** Fan = GPIO 14, Servo = GPIO 21, LED = GPIO 2

## Features

- 16-sensor weighted line error, 5 PID profiles, calibration sweep
- OLED menu: Start / Calibrate / PID / Speed / Line / Sensors / Motor test / Save
- WiFi dashboard optional (AP `IDLineBot`, pass `12345678`)
- Config persisted to NVS flash
