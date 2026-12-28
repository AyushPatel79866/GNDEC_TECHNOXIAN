# 16-Channel Line Follower

PID line-following robot with a **16-channel IR sensor array**. Primary target is ESP32-S3, with extra ports for RP2040 and STM32F411.

## MCU

| Variant | Board | Source |
|---------|-------|--------|
| **Primary** | **ESP32-S3** Dev Module | `16channel.ino`, `src/`, `esp32s3/` |
| Dual-core port | **RP2040** (Raspberry Pi Pico) | `rp2040/16ch_rp2040.ino` |
| No-radio port | **STM32F411** (Blackpill) | `stm32f411/16ch_stm32f411.ino` |
| Alternate build | ESP32-S3 | `variants/16channel_v2.ino` |

**Build:** `platformio run -e esp32-s3-devkitc-1` (or `-e rp2040`)
**Libraries:** Adafruit SSD1306, Adafruit GFX, ESP32Servo

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| IR line sensors (analog) | **16** | MUX channels 0–15: 4 left-edge + 8 middle + 4 right-edge |
| CD74HC4067 multiplexer | 1 | SIG → 1 ADC pin, EN → GND |
| SSD1306 OLED 128×64 | 1 | Live menu (I2C) |
| Push buttons | 4 | UP / DOWN / SELECT / BACK |
| Fan (optional) | 1 | GPIO 14 |
| Servo (optional) | 1 | GPIO 21 |

## Wiring

### ESP32-S3 (primary)

**Line sensor mux**

| MUX pin | GPIO |
|---------|------|
| S0 | 10 |
| S1 | 11 |
| S2 | 12 |
| S3 | 13 |
| SIG / COM | 1 (ADC1) |
| EN | GND |

**Motors (dual A4950, PWM 20 kHz)**

| Signal | GPIO |
|--------|------|
| Left AIN1 / AIN2 | 4 / 5 |
| Right BIN1 / BIN2 | 6 / 7 |

**OLED (SSD1306, 0x3C)**

| Signal | GPIO |
|--------|------|
| SDA | 8 |
| SCL | 9 |

**Buttons (active LOW)**

| Button | Function | GPIO |
|--------|----------|------|
| BTN1 | UP | 16 |
| BTN2 | DOWN | 15 |
| BTN3 | SELECT | 17 |
| BTN4 | BACK / STOP | 18 |

**Optional:** Fan = GPIO 14, Servo = GPIO 21

### RP2040 port (`rp2040/`)

| Signal | GPIO |
|--------|------|
| MUX S0–S3 | 10, 11, 12, 13 (consecutive — required) |
| MUX SIG | 28 (ADC) |
| OLED | I2C1 (Wire1), separate bus |

### STM32F411 port (`stm32f411/`)

Same pins as [`stm32lfr16`](../../../v1-stm32/code/stm32lfr16/README.md): OLED PB7/PB6, MUX PB15–PB12 + SIG PA2, motors L PB4/PB5, R PA9/PA8.

## Features

- Geometry-aware 16-sensor weights, 5 PID profiles, 7 s calibration
- Dual-core split on ESP32-S3/RP2040: control loop on one core, UI on the other
- Progressive speed ramp on straights, OLED menu, config in flash/EEPROM
