# Line Follower Robot — Version 2 (ESP32-S3)

- **Captain:** Arin Rawat
- **Category:** Line Follower (Open Category — TechnoXian 10.0 Zonal)
- **Role:** Competition-ready high-speed line follower featuring a custom 16-channel wide trapezoidal phototransistor array with per-channel decoupling, ESP32-S3 dual-core control loop, progressive speed ramping, and hairpin/junction handling.

## Gallery

<p align="center">
  <img src="images/lfr_v2_build.jpg" width="48%" alt="LFR V2 Assembled Robot" />
  <img src="images/lfr_v2_16ch_array_top_mux.jpg" width="48%" alt="16-Channel Trapezoidal Sensor Array with 104 Caps and MUX" />
</p>

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **ESP32 / ESP32-S3 Dev Module** | 1 | High-speed dual-core controller (`Core 1` 1 kHz PID, `Core 0` UI/WiFi) |
| 2 | **Infrared Emitters (IR LEDs)** | 16 | Track illumination |
| 3 | **Phototransistors / Photodiodes** | 16 | Reflected IR sensing (4 diagonal left + 8 center + 4 diagonal right) |
| 4 | **CD74HC4067 16-Channel Analog MUX** | 1 | Expands 16 analog channels to 1 ESP32-S3 ADC1 pin |
| 5 | **Ceramic Capacitors (`104` / 0.1 µF)** | 18+ | 16× sensor decoupling on array + 2× across DC motor terminals |
| 6 | **A4950 Dual Motor Driver Module** | 1 | Bidirectional 20 kHz LEDC PWM motor drive + slow-decay braking |
| 7 | **N20 Geared DC Motors (600 RPM, 12 V)** | 2 | Differential drive |
| 8 | **3D-Printed Wheels + Bat Grip Rubber** | 2 | Custom lightweight wheels with high-grip rubber wrap |
| 9 | **DC-DC Buck Converter** | 1 | Regulated 5 V / 3.3 V supply for ESP32-S3, MUX & OLED |
| 10 | **0.96" SSD1306 OLED Display (I2C, 0x3C)** | 1 | Live sensor graph, calibration & PID tuning UI |
| 11 | **Tactile Push Buttons** | 4 | `UP`, `DOWN`, `SELECT`, `BACK/STOP` |
| 12 | **12 V Li-Po Battery (XT60)** | 1 | Primary power source |
| 13 | **220 Ω Resistors** | 16 | IR emitter current limiting |
| 14 | **10 kΩ Resistors** | 16 | Phototransistor biasing & pull-down conditioning |

## Connections & Pinout

### Wiring Topology

```mermaid
flowchart LR
  BAT["12V Li-Po"] --> BUCK["Buck Converter (5V)"]
  BAT --> DRV["Dual A4950 Driver"]
  BUCK --> ESP["ESP32-S3 Dev Module"]
  ESP -- "GPIO 10..13 (S0..S3)" --> MUX["CD74HC4067 MUX"]
  ARR["16-ch Trapezoidal IR Array + 104 Caps"] -- "C0..C15" --> MUX
  MUX -- "SIG -> GPIO 1 (ADC1)" --> ESP
  ESP -- "GPIO 4/5 (L), GPIO 6/7 (R)" --> DRV
  DRV --> MOT["2x N20 600RPM Motors"]
  ESP -- "GPIO 8 SDA / GPIO 9 SCL" --> OLED["SSD1306 OLED (0x3C)"]
  BTN["4x Buttons (GPIO 15..18 -> GND)"] --> ESP
  ESP -. "Optional: GPIO 14 Fan / GPIO 21 Servo" .-> OPT["Auxiliary Actuators"]
```

### Pin Table (ESP32-S3 Primary Firmware)

| Subsystem | Signal | `16channel` GPIO | `LFRESP` GPIO | `14channel` GPIO |
|---|---|---|---|---|
| **CD74HC4067 MUX** | `S0 / S1 / S2 / S3` | `10 / 11 / 12 / 13` | `10 / 11 / 12 / 13` | `10 / 11 / 12 / 13` |
| | `SIG / COM (ADC1)` | `1` | `1` | `1` |
| | `EN` | `GND` | `GND` | `GND` |
| **Motors (A4950, 20 kHz)** | `Left AIN1 / AIN2` | `4 / 5` | `4 / 5` | `4 / 5` |
| | `Right BIN1 / BIN2` | `6 / 7` | `6 / 7` | `6 / 7` |
| **OLED SSD1306 (0x3C)** | `SDA / SCL` | `8 / 9` | `8 / 9` | `8 / 9` |
| **Buttons (Active LOW)** | `UP / DOWN / SELECT / BACK` | `16 / 15 / 17 / 18` | `15 / 16 / 17 / 18` | `17 / 15 / 18 / 16` |
| **Optional** | `Fan / Servo` | `14 / 21` | `14 / 21` (+ LED `2`) | `14 / 21` |

> **Multi-Port Firmware Note:** [`code/16channel/`](code/16channel/) also includes an RP2040 dual-core port ([`rp2040/16ch_rp2040.ino`](code/16channel/rp2040/16ch_rp2040.ino)) and an STM32F411 port ([`stm32f411/16ch_stm32f411.ino`](code/16channel/stm32f411/16ch_stm32f411.ino)), with [`platformio.ini`](code/16channel/platformio.ini) supporting both `esp32-s3-devkitc-1` and `rp2040`.

## Firmware Code ([`code/`](code/))

| Folder | Description | Key Features |
|---|---|---|
| [`code/16channel/`](code/16channel/) | Primary 16-ch competition codebase (`esp32s3/16ch_esp32s3.ino`, `16channel.ino`, `variants/16channel_v2.ino`, `rp2040/`, `stm32f411/`) | Dual-core 1 kHz control loop, progressive straight-line speed ramp, cluster-based hairpin pivot detection, 5 NVS PID profiles |
| [`code/LFRESP/`](code/LFRESP/) | Phone-free ESP32-S3 16-ch firmware (`LFRESP.ino`) | Full on-device OLED menu + optional SoftAP dashboard (`IDLineBot` / `12345678`) |
| [`code/14channel/`](code/14channel/) | 14-ch C-shaped array firmware (`14channel.ino`) | Geometry weights `{-85..+85}`, PLAN junction sequencer, SoftAP dashboard (`causmic2` / `12345678`) |

## Mechanical & CAD Design

- **Fusion 360 & STEP Assembly:** [`../cad/lfr2.0.f3d`](../cad/lfr2.0.f3d), [`../cad/lfr2.0.step`](../cad/lfr2.0.step)
- **Printable 3MF Parts:** [`../cad/body.3mf`](../cad/body.3mf) (`144.5 × 174.7 × 6 mm`), [`../cad/top.3mf`](../cad/top.3mf) (`91 × 71 × 25.5 mm`), [`../cad/pcb_support.3mf`](../cad/pcb_support.3mf), [`../cad/linkfront.3mf`](../cad/linkfront.3mf)
