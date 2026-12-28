# RC Aircraft — Version 2 (Joytrainer High-Wing Depron)

- **Captain:** Prince Kumar
- **Category:** RC Aircraft (RC Craft) — TechnoXian 10.0 Zonal
- **Airframe Design:** High-wing Depron foam trainer based on the **Joytrainer (`1050 mm` wingspan, 4-channel)** layout with rubber-band detachable wing mounting, 3D-printed main landing gear & motor mount, and high-visibility red/yellow and blue/white builds.

## Gallery

<p align="center">
  <img src="images/rc_plane_v2_trainer_gear.jpg" width="32%" alt="High-Wing Trainer with Landing Gear" />
  <img src="images/rc_plane_v2_red_yellow_airframe.jpg" width="32%" alt="Red and Yellow Joytrainer Depron Build" />
  <img src="images/rc_plane_v2_blue_wing_fuselage.jpg" width="32%" alt="Nose BLDC and Wing Servo Wiring" />
</p>
<p align="center">
  <img src="images/rc_plane_v2_hand_launch.jpg" width="32%" alt="Hand Launch Test" />
  <img src="images/rc_plane_v2_flight_1.jpg" width="32%" alt="In-Flight Test 1" />
  <img src="images/rc_plane_v2_flight_2.jpg" width="32%" alt="In-Flight Test 2" />
</p>

## Plans & Structural Templates ([`plans/`](plans/))

| Plan File | Format | Description |
|---|---|---|
| [`plans/A4_Joytrainer_mini_1.6.pdf`](plans/A4_Joytrainer_mini_1.6.pdf) | A4 Tiled PDF (12 pages) | Printable A4 templates for 1050 mm wingspan Joytrainer (ailerons, elevator, rudder, throttle) |
| [`plans/Joytrainer_mini_1.3_A1.pdf`](plans/Joytrainer_mini_1.3_A1.pdf) | A1 Sheet (3 pages) | Large-format cut sheets |
| [`plans/Joytrainer_mini_1.3_A0.pdf`](plans/Joytrainer_mini_1.3_A0.pdf) | A0 Sheet (2 pages) | Full-size plotter sheets |
| [`plans/ENJoytrainer-v2.1-Parts-A4.pdf`](plans/ENJoytrainer-v2.1-Parts-A4.pdf) | A4 Tiled PDF (18 pages) | Large Joytrainer v2.1 wing & fuselage ribs/parts |
| [`plans/ENJoytrainer-v2.1-Storch-modifyed-A0-2.pdf`](plans/ENJoytrainer-v2.1-Storch-modifyed-A0-2.pdf) | A0 Sheet | Modified Storch-wing Joytrainer v2.1 reference sheet |

## Hardware Components Required (BOM)

| Sr. No. | Component | Qty | Purpose |
|---|---|---|---|
| 1 | **Depron Foam Sheets (`500 × 650 × 5 mm`)** | 3 | Box fuselage, cambered wing & tail stabilizers |
| 2 | **Brushless DC (BLDC) Motor (`A2212`)** | 1 | Nose-mounted tractor propulsion |
| 3 | **30A Brushless ESC (w/ 5V BEC)** | 1 | Speed controller & RX/servo BEC |
| 4 | **Servo Motors (`SG90`)** | 4 | Ailerons, elevator & rudder actuation |
| 5 | **Steel Push Rods (`D1.5 × 25 cm`)** | 4 | Control surface mechanical linkage |
| 6 | **Propeller (`8045` / `8060`) + Propeller Saver** | 1 Set | Thrust + crash protection |
| 7 | **FlySky Transmitter & Receiver (`FS-i6` / `FS-i6X`)** | 1 Set | 4-channel radio link |
| 8 | **3S Li-Po Battery** | 1 | Flight power |
| 9 | **Flat Rubber Bands (`150 mm`) + Bamboo Skewers** | Set | Detachable shock-absorbing wing retention |
| 10 | **3D-Printed Landing Gear & Motor Mount** | 1 Set | Ground taxi/landing support ([`../cad/RC_MOUNT.3mf`](../cad/RC_MOUNT.3mf)) |

## Connections & Flight Testing

- **Channel Mapping:** `CH1` Ailerons, `CH2` Elevator, `CH3` Throttle (`30A ESC`), `CH4` Rudder (identical to V1 FlySky layout).
- **Wing Attachment:** High-wing saddle secured via crossed `150 mm` rubber bands over `5 mm` bamboo skewer dowels (seen clearly in `rc_plane_v2_trainer_gear.jpg` and `rc_plane_v2_blue_wing_fuselage.jpg`), allowing the wing to shift safely on hard landings instead of tearing the foam fuselage.
- **Flight Validation:** Tested with both hand-launch (`rc_plane_v2_hand_launch.jpg`) and wheeled ground rollouts, confirming stable glide and banked turns (`rc_plane_v2_flight_1.jpg`, `rc_plane_v2_flight_2.jpg`).
