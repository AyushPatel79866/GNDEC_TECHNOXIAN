# RC Aircraft (RC Craft) — V1 & V2

GNDEC developed **2 fixed-wing Depron foam RC aircraft** for the **TechnoXian 10.0 RC Aircraft Competition**, combining lightweight 5 mm Depron construction, brushless propulsion, 3D-printed motor/landing mounts, and 4-channel FlySky radio control.

## Aircraft Lineup

| Aircraft | Captain | Airframe Style | Propulsion | Control Surfaces | Folder |
|---|---|---|---|---|---|
| **RC Aircraft V1 (`CAUSMIC`)** | Armaan Dugh | Tractor Depron sports/aerobatic airframe (`"CAUSMIC"`) | `A2212` BLDC + `30A ESC` + `8045/8060` prop + `3S Li-Po` | 4× Servos (Aileron L/R, Elevator, Rudder) + D1.5 push rods | [`v1-causmic/`](v1-causmic/) |
| **RC Aircraft V2 (`Joytrainer`)** | Prince Kumar | High-wing rubber-band Depron trainer w/ landing gear | `A2212` BLDC + `30A ESC` + prop saver + `3S Li-Po` | 4× Servos (2× Aileron, Elevator, Rudder) + D1.5 push rods | [`v2-joytrainer/`](v2-joytrainer/) |

## Shared Radio & Power Wiring (FlySky 4-Channel Setup)

```mermaid
flowchart LR
  LIPO["3S Li-Po Battery (11.1V, XT60/T-Plug)"] --> ESC["30A Brushless ESC (w/ 5V BEC)"]
  ESC -- "3-Phase Wires" --> BLDC["A2212 BLDC Motor + Prop + Prop Saver"]
  ESC -- "CH3 Throttle + 5V BEC" --> RX["FlySky Receiver (FS-iA6 / FS-iA6B)"]
  TX["FlySky FS-i6 / FS-i6X Transmitter (2.4 GHz)"] -. "RF Link" .-> RX
  RX -- "CH1" --> AIL["Aileron Servo(s) (Y-Harness / Dual CH)"]
  RX -- "CH2" --> ELE["Elevator Servo"]
  RX -- "CH4" --> RUD["Rudder Servo"]
```

## 3D-Printed CAD Mounts & Airframe Hardware ([`cad/`](cad/))

| File | Purpose | Preview |
|---|---|---|
| [`cad/rcmount.3mf`](cad/rcmount.3mf), [`cad/RC_MOUNT.f3d`](cad/RC_MOUNT.f3d), [`cad/A2212BLDCMount.stl`](cad/A2212BLDCMount.stl) | 3D-printed A2212 BLDC firewall & fuselage slot mount | ![RC Motor Mount](../media/cad-previews/rc_motor_mount.png) |
| [`cad/rc_mount_2_3_degree.f3d`](cad/rc_mount_2_3_degree.f3d) | Angled (`2–3°` down/right thrust) BLDC mount for torque compensation | ![RC Mount 2-3 deg](../media/cad-previews/rc_motor_mount_2_3deg.png) |
| [`cad/arinrc.f3d`](cad/arinrc.f3d) | Alternate nose/firewall motor mount | ![Arin RC Mount](../media/cad-previews/rc_motor_mount_arin.png) |
| [`cad/skew_support4.5.f3d`](cad/skew_support4.5.f3d) | `4.5 mm` bamboo skewer / wing-rubber retention bracket | ![Skewer Support](../media/cad-previews/rc_skewer_support.png) |
| [`cad/training.f3d`](cad/training.f3d), [`cad/training.step`](cad/training.step), [`cad/training.3mf`](cad/training.3mf) | Electronics/battery tray & trainer mount assembly | ![Training Mount](../media/cad-previews/training_mount.png) |
| [`cad/BOX.3mf`](cad/BOX.3mf), [`cad/lid.3mf`](cad/lid.3mf) | Protective electronics enclosure & lid | — |
