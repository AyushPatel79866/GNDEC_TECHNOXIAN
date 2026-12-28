# Line Follower Robots (LFR) — V1, V2 & 3 Sensor Arrays

GNDEC fielded **2 autonomous Line Follower Robots** in the TechnoXian 10.0 Open Category alongside **3 distinct IR line-sensing arrays** evaluated across development and competition.

## Version Comparison

| Specification | LFR V1 ([`v1-stm32/`](v1-stm32/)) | LFR V2 ([`v2-esp32s3/`](v2-esp32s3/)) |
|---|---|---|
| **Captain** | Mohammad Aftab | Arin Rawat |
| **Microcontroller** | STM32 Black Pill (`STM32F401CCU6` / `STM32F411CEU6`) | ESP32 / ESP32-S3 Dev Module |
| **Sensor Array** | 14-ch C-shaped custom IR array (black photodiodes) | 16-ch wide trapezoidal custom IR array (phototransistors + `104` caps) |
| **Multiplexer** | `CD74HC4067` 16-ch Analog MUX | `CD74HC4067` 16-ch Analog MUX |
| **Motor Driver** | Dual `A4950` H-bridge (20 kHz PWM) | Dual `A4950` H-bridge (20 kHz PWM) |
| **Motors & Wheels** | 2× 600 RPM N20 geared DC + 3D-printed wheels w/ bat-grip rubber | 2× 600 RPM N20 geared DC + 3D-printed wheels w/ bat-grip rubber |
| **UI & Telemetry** | 128×64 SSD1306 OLED + 4 push buttons (offline only) | 128×64 SSD1306 OLED + 4 push buttons + optional WiFi SoftAP dashboard |
| **Power** | 12 V Li-Po + Buck converter + motor ceramic noise caps | 12 V Li-Po + Buck converter + motor ceramic noise caps |
| **Firmware Folder** | [`v1-stm32/code/`](v1-stm32/code/) (`stm32lfr16`, `16ch_stm32f411_ramp`) | [`v2-esp32s3/code/`](v2-esp32s3/code/) (`16channel`, `LFRESP`, `14channel`) |

## Sensor Arrays (Total 3 Arrays)

See [`sensor-arrays/README.md`](sensor-arrays/README.md) for photos, geometry, resistor/capacitor networks, and weight tables for all 3 arrays:
1. **Array 1:** 14-Channel C-Shaped Custom IR Array (curved wings, 14 sensors)
2. **Array 2:** 16-Channel Wide Trapezoidal Custom IR Array (4 diagonal left + 8 straight center + 4 diagonal right, `104` caps + MUX)
3. **Array 3:** QTR Sensor Array (ELC experimental reference array) & alternate 16-ch scaled bench build

## 3D CAD Chassis & Design Files ([`cad/`](cad/))

| File | Description | Preview |
|---|---|---|
| [`cad/Mr.LFR.f3d`](cad/Mr.LFR.f3d) | Fusion 360 assembly for LFR V1 two-tier chassis | ![Mr LFR CAD](../media/cad-previews/mr_lfr_v1_chassis.png) |
| [`cad/lfr2.0.f3d`](cad/lfr2.0.f3d), [`cad/lfr2.0.step`](cad/lfr2.0.step) | Fusion 360 & STEP assembly for LFR V2 chassis | ![LFR V2 CAD](../media/cad-previews/lfr_v2_chassis.png) |
| [`cad/body.3mf`](cad/body.3mf) | Printable lower chassis frame (`144.5 × 174.7 × 6 mm`) | ![LFR Body 3MF](../media/cad-previews/lfr_body_3mf.png) |
| [`cad/top.3mf`](cad/top.3mf) | Printable upper electronics deck (`91 × 71 × 25.5 mm`) | ![LFR Top 3MF](../media/cad-previews/lfr_top_3mf.png) |
| [`cad/pcb_support.3mf`](cad/pcb_support.3mf) | PCB spacer/support bracket (`30 × 29.7 × 7.3 mm`) | — |
| [`cad/linkfront.3mf`](cad/linkfront.3mf) | Front sensor-bar linkage clip (`4.7 × 5.2 × 12.2 mm`) | — |
