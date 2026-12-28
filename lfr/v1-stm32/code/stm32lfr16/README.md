# STM32 16-Channel Line Follower

16-channel line follower for the **STM32F411 Blackpill** — no WiFi, all control on-device via OLED menu + 4 buttons.

## MCU

| Item | Value |
|------|-------|
| Board | **STM32F411** (Blackpill, STM32F411CEU6) |
| Core | Arduino_Core_STM32 (STM32duino) |
| File | `stm32lfr16.ino` |

**Libraries:** EEPROM (flash-emulated), IWatchdog, U8g2, Wire

## Sensors

| Sensor | Qty | Notes |
|--------|-----|-------|
| IR line sensors (analog) | **16** | MUX channels 0–15, weights −90…+90 |
| CD74HC4067 multiplexer | 1 | SIG → ADC, EN → GND |
| SSD1306 OLED 128×64 | 1 | Hardware I2C, U8g2 (addr 0x3C) |
| Push buttons | 4 | UP / DOWN / SELECT / BACK |
| Onboard LED | 1 | PC13 (active LOW) |

## Wiring (STM32F411 Blackpill)

### Line sensor mux

| MUX pin | STM32 pin |
|---------|-----------|
| S0 | PB15 |
| S1 | PB14 |
| S2 | PB13 |
| S3 | PB12 |
| SIG / COM | PA2 (ADC) |
| EN | GND |

### Motors (IN1/IN2 pair per motor)

| Motor | IN1 | IN2 |
|-------|-----|-----|
| Left | PB4 | PB5 |
| Right | PA9 | PA8 |

### OLED (SSD1306, 0x3C, I2C1 / Wire)

| Signal | STM32 pin |
|--------|-----------|
| SDA | PB7 |
| SCL | PB6 |

### Buttons (active LOW)

| Button | Function | STM32 pin |
|--------|----------|-----------|
| BTN1 | UP | PA4 |
| BTN2 | DOWN | PA5 |
| BTN3 | SELECT | PA3 |
| BTN4 | BACK | PA7 |

### Other

| Signal | Pin | Notes |
|--------|-----|-------|
| LED | PC13 | Active LOW on Blackpill |

## Features

- 5 PID profiles, 7 s calibration sweep, black/white line
- OLED menu: Follow / Calibrate / Sensor / Analog / Motor Test / PID / Speed / Line
- Junction + line-lost recovery, anti-wobble filtering
- Config saved to emulated EEPROM, 6 s watchdog
