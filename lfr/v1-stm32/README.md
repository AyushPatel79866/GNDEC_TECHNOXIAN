# Line Follower Robot — Version 1 (STM32 Black Pill)

- **Captain:** Mohammad Aftab
- **Category:** Line Follower (Open Category — TechnoXian 10.0 Zonal)
- **Role:** Baseline autonomous line-follower prototype validating discrete IR photodiode arrays, A4950 motor control, EMI suppression, and differential-drive mechanics.

## Gallery

<p align="center">
  <img src="images/lfr_v1_build.jpg" width="48%" alt="LFR V1 Assembled Robot" />
  <img src="images/lfr_v1_14ch_c_array_bottom.jpg" width="48%" alt="14-Channel C-Shaped Sensor Array" />
</p>

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **STM32F401CCU6 / STM32F411CEU6 (Black Pill)** | 1 | Main 32-bit ARM Cortex-M4 microcontroller |
| 2 | **Black Photodiodes** | 14–16 | Detect reflected IR light from black/white track |
| 3 | **Infrared Emitters (IR LEDs)** | 14–16 | Illuminate track surface |
| 4 | **CD74HC4067 16-Channel Analog MUX** | 1 | Multiplexes all IR channels into 1 MCU ADC pin |
| 5 | **A4950 Dual Motor Driver Module** | 1 | Bidirectional 20 kHz PWM motor speed & brake control |
| 6 | **N20 Geared DC Motors (600 RPM, 12 V)** | 2 | Differential drive propulsion |
| 7 | **3D-Printed Wheels + Bat Grip Rubber** | 2 | High-traction drive wheels (plus front ball caster) |
| 8 | **DC-DC Buck Converter** | 1 | Step-down voltage regulation (12 V → 5 V / 3.3 V) |
| 9 | **0.96" SSD1306 OLED Display (I2C, 0x3C)** | 1 | On-device menu, live sensor bar & PID status |
| 10 | **Tactile Push Buttons** | 4 | On-device navigation (`UP`, `DOWN`, `SELECT`, `BACK`) |
| 11 | **12 V Li-Po Battery (XT60)** | 1 | Primary power supply |
| 12 | **Ceramic Capacitors (`104` / 0.1 µF)** | 2+ | Soldered across motor terminals for brush EMI suppression |
| 13 | **220 Ω Resistors** | 14–16 | Current limiting for IR emitter LEDs |
| 14 | **10 kΩ Resistors** | 14–16 | Photodiode biasing & signal conditioning |

## Connections & Pinout

### Wiring Topology

```mermaid
flowchart LR
  BAT["12V Li-Po (XT60)"] --> BUCK["Buck Converter (5V/3.3V)"]
  BAT --> A4950["Dual A4950 Motor Driver"]
  BUCK --> MCU["STM32 Black Pill"]
  MCU -- "PB15..PB12 (S0..S3)" --> MUX["CD74HC4067 MUX"]
  ARRAY["IR Sensor Array (14/16-ch)"] -- "C0..C15" --> MUX
  MUX -- "SIG -> PA2 (ADC)" --> MCU
  MCU -- "PB4/PB5 (L), PA9/PA8 (R)" --> A4950
  A4950 -- "104 EMI Caps" --> MOTORS["2x N20 600RPM Motors"]
  MCU -- "PB7 SDA / PB6 SCL" --> OLED["SSD1306 OLED (0x3C)"]
  BTNS["4x Buttons (PA4/PA5/PA3/PA7 -> GND)"] --> MCU
```

### Pin Table (STM32 Firmware: [`code/stm32lfr16/stm32lfr16.ino`](code/stm32lfr16/stm32lfr16.ino))

| Subsystem | Signal | STM32 Pin | Notes |
|---|---|---|---|
| **CD74HC4067 MUX** | `S0 / S1 / S2 / S3` | `PB15 / PB14 / PB13 / PB12` | Channel address lines |
| | `SIG / COM` | `PA2` | 12-bit ADC analog input |
| | `EN` | `GND` | Always enabled |
| **Left Motor (A4950)** | `AIN1 / AIN2` | `PB4 / PB5` | PWM drive + slow-decay brake |
| **Right Motor (A4950)** | `BIN1 / BIN2` | `PA9 / PA8` | PWM drive + slow-decay brake |
| **OLED SSD1306 (I2C1)** | `SDA / SCL` | `PB7 / PB6` | Hardware I2C (`0x3C`, U8g2) |
| **Buttons (Active LOW)** | `UP / DOWN / SELECT / BACK` | `PA4 / PA5 / PA3 / PA7` | Internal pull-up |
| **Status LED** | `LED` | `PC13` | Active LOW onboard Blackpill LED |

## Firmware Code ([`code/`](code/))

| Variant | Description | Target |
|---|---|---|
| [`code/stm32lfr16/stm32lfr16.ino`](code/stm32lfr16/stm32lfr16.ino) | Primary offline STM32 Blackpill firmware: OLED menu (`Follow / Calibrate / Sensor / Analog / Motor Test / PID / Speed / Line Color`), 5 PID profiles, emulated EEPROM persistence, 6 s `IWatchdog` | STM32F411 / STM32duino |
| [`code/16ch_stm32f411_ramp/16ch_stm32f411.ino`](code/16ch_stm32f411_ramp/16ch_stm32f411.ino) | Enhanced STM32 port adding cluster-based **switchback / hairpin turn detection** and **progressive straight-line speed ramping** | STM32F411 / STM32duino |
| [`../../lfr/v2-esp32s3/code/14channel/`](../v2-esp32s3/code/14channel/) | 14-channel C-shaped sensor array reference firmware (`sensorPos` weights tuned for C-shaped array) | ESP32-S3 |

## Mechanical & Testing Notes

- **Chassis CAD:** [`../cad/Mr.LFR.f3d`](../cad/Mr.LFR.f3d) (two-tier 3D-printed frame with front sensor extension).
- **Traction Upgrade:** Wrapped bat-grip rubber around the 3D-printed N20 wheels to eliminate cornering slip.
- **Hardware Incidents Resolved:** Replaced a failed buck converter and a damaged `STM32F401CCU6` board discovered during early bench tests; added motor-terminal ceramic caps (`104`) to clean up sensor ADC spikes.
