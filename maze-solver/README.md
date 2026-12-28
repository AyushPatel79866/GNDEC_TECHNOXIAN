# Maze Solver Robots (Micromouse) — V1, V2 & Test Models

GNDEC competed in the **TechnoXian 10.0 Maze Solver (Open Category)** (`16 × 16` maze, `250 mm × 250 mm` cells, 4-cell center goal) with **2 autonomous Flood-Fill Maze Solver platforms**, backed by **4 phased hardware bench-test firmwares** and a **host C++ maze simulator**.

## Version Comparison

| Specification | Maze Solver V1 ([`v1-rp2040/`](v1-rp2040/)) | Maze Solver V2 ([`v2-rp2350/`](v2-rp2350/)) |
|---|---|---|
| **Captain** | Sifti Grover | Jagraj Babbar |
| **Microcontroller** | Raspberry Pi **RP2040** (Pico / 16 MB USB-C) | Raspberry Pi **RP2350A** (Pico 2) |
| **ToF Distance Sensors** | 3× `VL53L0X` / `VL53L1X` (Front, Left, Right, XSHUT-addressed; evolved from 1-ToF early testbed) | 3× `VL53L0X` (Left 45°, Front 0°, Right 45°, XSHUT-addressed) |
| **IMU** | `MPU6050` / `MPU6500` (raw I2C `0x68` yaw PID) | `MPU6050` (`MPU6050_light` yaw PID + drift auto-tune) |
| **Encoders** | 2× Quadrature N20 wheel encoders (`9.45 ticks/mm`) | 2× Quadrature N20 300 RPM encoders (`131.07 ticks/cm`) |
| **Motor Driver** | `A4950` Dual H-Bridge | `TB6612FNG` (Activity Report build) / `DRV8833` IN1/IN2 firmware map |
| **Algorithm** | Iterative Flood-Fill exploration + shortest-path replay + runtime maze/corner menu | Flood-Fill exploration (`16 × 16`) + path replay |
| **Test Models** | `phase1_test`, `phase2_test`, `tof_test`, `phase5_test`, `host_test/sim.cpp` | Built-in `STATE_DIAGNOSTICS` & `STATE_CALIBRATION` (`18 cm` run) |
| **Firmware Folder** | [`v1-rp2040/code/`](v1-rp2040/code/) | [`v2-rp2350/code/`](v2-rp2350/code/) |

## 3D CAD & Mechanical Test Frames ([`cad/`](cad/))

| File | Description | Preview |
|---|---|---|
| [`cad/mazev3.f3z`](cad/mazev3.f3z), [`cad/nes_base_recovered.f3d`](cad/nes_base_recovered.f3d) | White 3D-printed 3× ToF pocketed lower chassis for Maze Solver V2 | ![Maze V2 Base](../media/cad-previews/maze_v2_base.png) |
| [`cad/base.3mf`](cad/base.3mf) | `100 × 100 × 49 mm` 4-post modular test chassis base | ![Test Base](../media/cad-previews/test_base_3mf.png) |
| [`cad/top_plate.3mf`](cad/top_plate.3mf) | `100 × 100 × 2 mm` perforated upper mounting plate | ![Test Top Plate](../media/cad-previews/test_topplate_3mf.png) |
| [`cad/with_new_hole_mount_.3mf`](cad/with_new_hole_mount_.3mf) | `100 × 100 × 74.8 mm` revised test chassis with elevated mount bracket | — |
