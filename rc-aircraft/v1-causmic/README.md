# RC Aircraft — Version 1 ("CAUSMIC")

- **Captain:** Armaan Dugh
- **Category:** RC Aircraft (RC Craft) — TechnoXian 10.0 Zonal
- **Airframe Design:** Custom 5 mm Depron foam tractor fuselage (`"CAUSMIC — LEGENDS FLY. THE REST WATCH..."`) with carbon/skewer wing spar reinforcement, high-visibility black/yellow/white wing striping, and 3D-printed motor firewall mounts.

## Gallery

<p align="center">
  <img src="images/rc_plane_v1_causmic_airframe.jpg" width="32%" alt="CAUSMIC Depron Fuselage and Wing" />
  <img src="images/rc_plane_v1_propulsion_servos.jpg" width="32%" alt="BLDC Motor, Propeller, 3S LiPo and Servos" />
  <img src="images/rc_plane_v1_top_wing_mounts.jpg" width="32%" alt="Top Wing Layout and 3D-Printed Mounts" />
</p>

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **Depron Foam Sheets (`500 × 650 × 5 mm`)** | 3 | Lightweight fuselage, wing & empennage construction |
| 2 | **Brushless DC (BLDC) Motor (`A2212` 1000KV / 1400KV)** | 1 | Main tractor propulsion |
| 3 | **30A Brushless ESC (2–4S w/ 5V BEC)** | 1 | BLDC throttle regulation & 5 V receiver/servo power |
| 4 | **9g Micro Servo Motors (`SG90`)** | 4 | Control surface actuation (2× Ailerons, 1× Elevator, 1× Rudder) |
| 5 | **Steel Push / Pull Rods (`D1.5 × 25 cm`)** | 4 | Mechanical linkage between servo horns and control horns |
| 6 | **Propeller (`8045` / `8060`) + 3.17 mm Propeller Saver** | 1 Set | Forward thrust generation + impact protection via rubber O-ring |
| 7 | **FlySky Transmitter & Receiver (`FS-i6` / `FS-i6X`)** | 1 Set | 2.4 GHz wireless flight control |
| 8 | **3S Li-Po Battery (`2200 mAh` 11.1 V, XT60)** | 1 | Primary flight battery |
| 9 | **Bamboo Skewers / Spar Rod + Battery Straps** | Set | Wing spars, rubber-band pegs & battery retention |
| 10 | **3D-Printed Motor Mount (`0°` / `2–3°` thrust angle)** | 1 | Rigid firewall attachment ([`../cad/rcmount.3mf`](../cad/rcmount.3mf)) |

## Connections & Channel Mapping

| FlySky RX Channel | Connected Component | Function |
|---|---|---|
| **CH1** | Aileron Servo(s) (via Y-lead or split) | Roll control |
| **CH2** | Elevator Servo | Pitch control |
| **CH3** | 30A ESC Signal Lead (also supplies 5 V BEC to RX) | Motor throttle |
| **CH4** | Rudder Servo | Yaw control |
| **Power Bus** | `3S Li-Po` → XT60 → `30A ESC` → 3× bullet connectors → `BLDC` | Propulsion & BEC power |

## Build & Setup Notes

- **Thrust Angle:** Uses [`../cad/rc_mount_2_3_degree.f3d`](../cad/rc_mount_2_3_degree.f3d) (`2–3°` right/down thrust offset) to counter propeller torque roll and pitch-up under high throttle.
- **Control Surfaces:** Hinged with fiber/packing tape and linked via `D1.5` steel push rods; checked pre-flight for neutral trim and opposite-deflection aileron travel.
- **CG Balancing:** 3S Li-Po battery positioned forward along the nose shelf with zip-ties/straps to keep Center of Gravity at ~25–30% wing chord from the leading edge.
