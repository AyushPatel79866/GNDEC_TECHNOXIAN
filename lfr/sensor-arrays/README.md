# LFR Sensor Arrays (Total: 3 Sensor Arrays)

The GNDEC robotics team fabricated and evaluated **3 Line Follower Robot sensor arrays** across LFR V1, LFR V2, and ELC laboratory benchmarking.

---

## Summary of All 3 Arrays

| Array # | Configuration | Channels | Sensing Element | Geometry | Companion Firmware |
|---|---|---|---|---|---|
| **Array 1** | Custom Perfboard + `CD74HC4067` | **14** (`C0–C13`) | Black Photodiodes + IR LEDs | Curved **C-shape** (ends wrap forward/inward) | [`14channel.ino`](../v2-esp32s3/code/14channel/14channel.ino) |
| **Array 2** | Custom Perfboard + `104` Caps + `CD74HC4067` | **16** (`C0–C15`) | Phototransistors / Photodiodes + IR LEDs | **Wide Trapezoidal / Chevron** (4 diagonal left + 8 center + 4 diagonal right, ~14.5 cm span) | [`16channel`](../v2-esp32s3/code/16channel/), [`LFRESP`](../v2-esp32s3/code/LFRESP/), [`stm32lfr16`](../v1-stm32/code/stm32lfr16/) |
| **Array 3** | **QTR Sensor Array** (+ V1/V2 Scaled Bench Iteration) | Commercial QTR module / 16-ch test | Integrated IR reflective sensors | Linear reference bar (used at ELC for baseline reflectance & threshold benchmarking) | Evaluated at ELC Lab before finalizing custom arrays |

---

## Array 1 — 14-Channel C-Shaped Custom IR Array

<p align="center">
  <img src="images/array1_14ch_c_shaped_bottom.jpg" width="60%" alt="14-Channel C-Shaped Custom IR Array" />
</p>

- **Physical Design:** Hand-cut green perfboard in a forward-swept C-profile with white insulating side skirts (`220 Ω` emitter resistors + `10 kΩ` receiver biasing resistors + central 16-pin bus header to `CD74HC4067` MUX).
- **Sensor Position Weights (`14channel.ino`):**
  ```cpp
  {-85, -72, -58, -46, -33, -20, -7, 7, 20, 33, 46, 58, 72, 85}
  ```
- **Strength:** Outer forward-curved wings detect 90° corners and acute intersections earlier before the chassis overshoots the turn.

---

## Array 2 — 16-Channel Wide Trapezoidal Custom IR Array

<p align="center">
  <img src="images/array2_16ch_trapezoidal_front_left.jpg" width="48%" alt="16-Channel Front Left & Center" />
  <img src="images/array2_16ch_trapezoidal_front_right.jpg" width="48%" alt="16-Channel Center & Right" />
</p>
<p align="center">
  <img src="images/array2_16ch_trapezoidal_back_mux.jpg" width="48%" alt="16-Channel Back with 104 Caps and Horizontal MUX" />
  <img src="images/array3_16ch_scaled_layout_15cm.jpg" width="48%" alt="16-Channel Array Iteration Measured Against 15 cm Scale" />
</p>

- **Physical Design:**
  - **Front:** 8 center channels (`#52..#21` silk grid spacing) flanked by 4 angled channels on each side wing (16 total IR pairs).
  - **Back:** Per-channel **`104` (0.1 µF) ceramic decoupling capacitors** soldered directly alongside the signal traces, feeding a **`CD74HC4067`** 16-channel analog multiplexer (`S0–S3`, `SIG`, `EN=GND`).
  - **Span:** ~14.5 cm tip-to-tip (verified against the 15 cm scale photo extracted from `lfr2.0.f3d`), built in two MUX header orientations (horizontal down-facing header and vertical side-facing header).
- **Sensor Position Weights (`16channel` / `LFRESP` / `stm32lfr16`):**
  ```cpp
  {-90, -78, -66, -54, -42, -30, -18, -6, 6, 18, 30, 42, 54, 66, 78, 90}
  ```
- **Why 16-Channel Trapezoidal Replaced C-Shape:** Faster line re-acquisition on sharp switchbacks and hairpins when paired with cluster-based peak error selection (`CLUSTER_GAP = 1`, `HAIR_ERR = 66.0f`) instead of naive global averaging.

---

## Array 3 — QTR Sensor Array (ELC Experimental Reference)

- Listed in the institutional **Activity Report (ELC Equipment Table, Sr. No. 4)**:
  > *"QTR Sensor Array — Used for experimental testing and evaluation of Line Follower Robot sensing and line-detection techniques."*
- Served as the baseline reflectance & calibration reference against which the custom 14-channel photodiode and 16-channel phototransistor+`104`-capacitor arrays were benchmarked for ambient light immunity and edge response speed.

---

## Shared Electrical Schematic (Per Channel → MUX → MCU)

```
  VCC (3.3V/5V) ──[ 220 Ω ]──► IR Emitter LED ──► GND
  VCC (3.3V/5V) ──► Phototransistor / Photodiode ──┬──► MUX Channel (C0..C15)
                                                   ├──[ 10 kΩ ]──► GND
                                                   └──[ 104 / 0.1µF ]──► GND
```
