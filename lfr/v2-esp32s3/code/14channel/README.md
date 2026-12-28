# 14-Channel Line Follower

PID line-following robot with a **14-channel IR sensor array**, on-device OLED menu, and optional WiFi dashboard.

## MCU

| Item | Value |
|------|-------|
| Board | **ESP32-S3** Dev Module |
| Framework | Arduino (ESP32 core 3.x) |
| File | `14channel.ino` |

**Libraries:** ESPAsyncWebServer + AsyncTCP, ESP32Servo, Adafruit SSD1306, Adafruit GFX

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| IR line sensors (analog) | **14** | C-shaped array on MUX channels 0–13 |
| CD74HC4067 multiplexer | 1 | 16-ch MUX; SIG → 1 ADC pin, EN → GND |
| SSD1306 OLED 128×64 | 1 | Status + phone-free menu (I2C) |
| Push buttons | 4 | UP / DOWN / SELECT / BACK |
| Fan (optional) | 1 | GPIO 14 |
| Pick/Place servo (optional) | 1 | GPIO 21 |

## Wiring (ESP32-S3)

### Line sensor mux

| MUX pin | ESP32-S3 GPIO |
|---------|---------------|
| S0 | GPIO 10 |
| S1 | GPIO 11 |
| S2 | GPIO 12 |
| S3 | GPIO 13 |
| SIG / COM | GPIO 1 (ADC1) |
| EN | GND |

### Motors (dual A4950, PWM 20 kHz)

| Signal | GPIO |
|--------|------|
| Left AIN1 | 4 |
| Left AIN2 | 5 |
| Right BIN1 | 6 |
| Right BIN2 | 7 |

### OLED (SSD1306, addr 0x3C)

| Signal | GPIO |
|--------|------|
| SDA | 8 |
| SCL | 9 |

### Buttons (active LOW)

| Button | Function | GPIO |
|--------|----------|------|
| BTN1 | UP | 17 |
| BTN2 | DOWN | 15 |
| BTN3 | SELECT / EDIT | 18 |
| BTN4 | BACK / STOP | 16 |

### Optional

| Peripheral | GPIO |
|------------|------|
| Fan | 14 |
| Servo | 21 |

## Features

- 5 editable PID profiles, black/white line support, 7 s calibration sweep
- PLAN editor: after N junctions → action (turns, stop, fan, pick/place)
- WiFi SoftAP dashboard (live sensors, sliders, RC pad) + full OLED menu
- Config saved to NVS flash
