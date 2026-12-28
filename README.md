# GNDEC TechnoXian 10.0 Zonal — Robotics Archive

Official hardware, firmware, CAD, wiring, and test-model repository for **Guru Nanak Dev Engineering College (GNDEC), Ludhiana** (Causmic Club / Embedded Learning Centre) at **TechnoXian 10.0 (Zonal Level)** held at **Amity University, Mohali** (1–2 August, 2026).

---

## Repository Structure

| Category | Builds / Versions | Highlight | Directory |
|---|---|---|---|
| **Line Follower Robots (LFR)** | V1 (`STM32 Blackpill`) & V2 (`ESP32-S3`) + **3 Sensor Arrays** | Custom 14-ch C-shaped & 16-ch trapezoidal IR arrays, `CD74HC4067` MUX, dual `A4950`, OLED + 4-button menu, dual-core PID + progressive ramp | [`lfr/`](lfr/) |
| **Maze Solver Robots** | V1 (`RP2040 Pico`) & V2 (`RP2350A Pico 2`) + **Bench Test Models & Simulator** | Flood-fill pathfinding, 3× `VL53L0X/L1X` ToF, `MPU6050/6500` gyro turns, encoder odometry, phased test harnesses + C++17 host simulator | [`maze-solver/`](maze-solver/) |
| **RC Aircraft (RC Planes)** | V1 (`CAUSMIC`) & V2 (`Joytrainer`) | 5 mm Depron foam airframes, `A2212` BLDC + `30A ESC`, 4× servos, FlySky `FS-i6/i6X`, 3D-printed motor & landing gear mounts, PDF airframe plans | [`rc-aircraft/`](rc-aircraft/) |
| **CAD Previews & Event Media** | Fusion 360 / 3MF / STEP renders & competition photos | Team captains, Amity University event floor, soldering prep, track runs | [`media/`](media/) |
| **Activity Summary** | Guide, ELC equipment, challenges & outcomes | Synthesized technical overview from the institutional Activity Report | [`docs/ACTIVITY_SUMMARY.md`](docs/ACTIVITY_SUMMARY.md) |

---

## Quick Showcase

### 1. Line Follower Robots (`2 Builds` + `3 Sensor Arrays`)
- **LFR V1** (`Capt. Mohammad Aftab`) — STM32 Black Pill (`STM32F401CCU6` / `STM32F411`), 14-channel C-shaped photodiode array, `CD74HC4067` MUX, `A4950` driver, 600 RPM N20 motors, 3D-printed wheels wrapped in bat-grip rubber. → [`lfr/v1-stm32/`](lfr/v1-stm32/)
- **LFR V2** (`Capt. Arin Rawat`) — ESP32-S3, custom 16-channel wide trapezoidal phototransistor array (`4 diagonal + 8 center + 4 diagonal`) with `104` decoupling capacitors, `CD74HC4067` MUX, dual `A4950`, OLED + optional WiFi SoftAP dashboard. → [`lfr/v2-esp32s3/`](lfr/v2-esp32s3/)
- **3 LFR Sensor Arrays** — Full breakdown of the 14-ch C-shaped array, 16-ch wide trapezoidal array, and experimental QTR sensor array used during ELC benchmarking. → [`lfr/sensor-arrays/`](lfr/sensor-arrays/)

### 2. Maze Solver Robots (`2 Builds` + `5 Test Harnesses / Simulators`)
- **Maze Solver V1** (`Capt. Sifti Grover`) — Raspberry Pi RP2040 (`Pico`), `VL53L0X/L1X` ToF wall sensors, `MPU6050/MPU6500` IMU, `A4950` driver, quadrature encoders, OLED + buttons, **4 phased hardware test builds** (`phase1_test`, `phase2_test`, `tof_test`, `phase5_test`) + **host C++17 maze simulator** (`host_test/sim.cpp`). → [`maze-solver/v1-rp2040/`](maze-solver/v1-rp2040/)
- **Maze Solver V2** (`Capt. Jagraj Babbar`) — Raspberry Pi RP2350A (`Pico 2`), 3× `VL53L0X` ToF (Front, Left 45°, Right 45°), `MPU6050` IMU, `TB6612FNG` / `DRV8833` motor driver, N20 encoder motors, `INA3221` power monitor, built-in diagnostics & 18 cm calibration mode. → [`maze-solver/v2-rp2350/`](maze-solver/v2-rp2350/)

### 3. RC Aircraft (`2 Planes` + `Plans & 3D Mounts`)
- **RC Aircraft V1 — CAUSMIC** (`Capt. Armaan Dugh`) — 5 mm Depron mid/low-wing airframe, `A2212` BLDC + `30A ESC`, 4× `SG90` servos, `3S Li-Po`, FlySky TX/RX, 3D-printed motor mounts (`0°` and `2–3°` thrust angle). → [`rc-aircraft/v1-causmic/`](rc-aircraft/v1-causmic/)
- **RC Aircraft V2 — Joytrainer** (`Capt. Prince Kumar`) — High-wing Depron trainer with rubber-band wing mount, 3D-printed landing gear, `A2212` BLDC + `30A ESC`, 4× servos, complete A0/A1/A4 PDF plans included. → [`rc-aircraft/v2-joytrainer/`](rc-aircraft/v2-joytrainer/)

---

## Event Gallery

<p align="center">
  <img src="media/event/gndec_contingent_amity.jpg" width="48%" alt="GNDEC Contingent at Amity University" />
  <img src="media/event/team_captains_amity.jpg" width="48%" alt="Team Captains at Amity University" />
</p>
<p align="center">
  <img src="media/event/lfr_track_inspection.jpg" width="32%" alt="LFR Track Inspection" />
  <img src="media/event/rc_aircraft_team.jpg" width="32%" alt="RC Aircraft Team" />
  <img src="media/event/lfr_soldering_prep.jpg" width="32%" alt="LFR Bench Preparation" />
</p>

---

## Credits & Acknowledgements

- **Institution:** Guru Nanak Dev Engineering College (GNDEC), Ludhiana
- **Lab & Facility:** Embedded Learning Centre (ELC) & Causmic Club
- **Faculty Guide:** Dr. Randhir Singh (Department of Applied Sciences)
- **ELC Lab In-Charge:** Prof. Gagandeep Singh Sodhi
- **Organizing Student Lead:** Ayush Patel (ECE)
- **Firmware Source Reference:** [`arnoxarin/robocodes`](https://github.com/arnoxarin/robocodes)
