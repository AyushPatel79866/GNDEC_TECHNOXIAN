# Activity Report Reference Summary

Synthesized technical record from the institutional **TechnoXian 10.0 (Zonal) Activity Report** for Guru Nanak Dev Engineering College (GNDEC), Ludhiana, covering the **2 Line Follower Robots**, **2 Maze Solver Robots**, and **2 RC Aircraft**.

## Event Details

| Field | Details |
|---|---|
| **Competition** | TechnoXian 10.0 — Zonal Level Robotics Championship |
| **Dates** | 1 August 2026 – 2 August 2026 |
| **Venue** | Amity University, Mohali (Chandigarh), In-Person |
| **Faculty Guide** | Dr. Randhir Singh (Department of Applied Sciences, GNDEC) |
| **ELC Lab In-Charge** | Prof. G. S. Sodhi |
| **Student Organizing Lead** | Ayush Patel (ECE) |
| **Total Contingent** | 37 Participants |

## Categories & Team Captains

| Category | Entries | Captain / Lead |
|---|---|---|
| **Line Follower Robot (Open)** — V1 | 1 | Mohammad Aftab |
| **Line Follower Robot (Open)** — V2 | 1 | Arin Rawat |
| **Maze Solver Robot (Open)** — V1 | 1 | Sifti Grover |
| **Maze Solver Robot (Open)** — V2 | 1 | Jagraj Babbar |
| **RC Aircraft (RC Craft)** — V1 | 1 | Armaan Dugh |
| **RC Aircraft (RC Craft)** — V2 | 1 | Prince Kumar |

## Equipment Used at Embedded Learning Centre (ELC)

| Sr. No. | Resource | Purpose |
|---|---|---|
| 1 | **2× Workstations** | 3D CAD modelling (`Fusion 360`), mechanical & PCB design |
| 2 | **3D Printer** | Rapid prototyping of LFR/Maze Solver chassis frames, wheel hubs & RC motor mounts |
| 3 | **Soldering Station** | Hand assembly of custom 14-ch & 16-ch IR sensor arrays and power distribution boards |
| 4 | **QTR Sensor Array** | Experimental line-sensing benchmarking before finalizing custom photodiode/phototransistor arrays |
| 5 | **Servo Motors** | Flight control surface linkage testing on RC Aircraft |

## Key Engineering Challenges & Resolutions

1. **Line Follower Sensor Noise & Ambient Drift:** Initial discrete black-photodiode arrays produced inconsistent readings under venue lighting. Resolved by building custom arrays with `220 Ω` emitter limiting resistors, `10 kΩ` biasing resistors, `0.1 µF` (`104`) ceramic decoupling capacitors across each channel, and a `CD74HC4067` multiplexer, plus adding ceramic capacitors across N20 motor terminals to suppress brush EMI.
2. **Wheel Traction on Competition Tracks:** Bare 3D-printed wheels slipped during high-speed cornering. Wrapping **cricket bat-grip rubber** around the printed rims dramatically improved grip.
3. **Power & MCU Failures During Testing:** Early LFR V1 bench testing damaged one buck converter and one `STM32F401CCU6` board; resolved via power-rail verification and regulated buck separation.
4. **Maze Solver Wall Sensing & Turning Precision:** Single-ToF prototypes required rotating to scan side walls. Upgrading to **3× `VL53L0X` ToF sensors** (Front, Left, Right) paired with **`MPU6050/MPU6500` yaw PID** and quadrature encoders enabled continuous corridor centering and repeatable 90°/180° turns.
5. **RC Aircraft Center of Gravity (CG) & Motor Thrust Line:** Solved via 5 mm Depron structural ribbing, bamboo/carbon spars, LiPo placement adjustments, and 3D-printed `0°` and `2–3°` down/right-thrust motor mounts.
