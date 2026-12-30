# Momentum-based Attitude Control Simulator (ADCS-1)

EC300 Control Systems, Group 20, NIT Goa

**Team:** Kartikey Tiwari, Kathan Kuchekar, Mayuresh Nalavade

[![Demo video](docs/media/demo_thumbnail.JPG)](https://drive.google.com/file/d/1wtIBcwjpKxcyAmiBpySV5_8BWWvSLD9M/view?usp=sharing)

**Demo video:** [Watch on drive](https://drive.google.com/file/d/1wtIBcwjpKxcyAmiBpySV5_8BWWvSLD9M/view?usp=sharing)

## Overview
A single-axis attitude control system for a simulated CubeSat. An internal
reaction wheel provides the control torque, so there are no thrusters and no
aerodynamic surfaces. The body is modeled as a double integrator, derived from
conservation of angular momentum between the body and the wheel.

The controller (PD and lead compensator) is designed for a target phase margin
and checked with Bode, root locus and Nyquist analysis. It is then verified in
Python simulation, and finally run on the built hardware.

## Progress
- [x] Phase 0: Specifications
- [x] Phase 1: Mathematical modeling
- [x] Phase 2: PD controller design (Bode, root locus, Nyquist)
- [x] Phase 2b: Lead compensator design (matches target PM exactly)
- [x] Phase 3: Python simulation (step response, disturbance rejection, 2-DOF prefilter)
- [x] Phase 4: Hardware build
- [x] Phase 5: Firmware
- [ ] Phase 6: Kalman filter, friction feedforward, saturation demo

## Plant Model
G(s) = 1 / (J_b s²), derived from conservation of angular momentum between
the body (J_b) and the reaction wheel (J_w).

| Parameter | Value | Source |
|---|---|---|
| J_b (body), used for design and simulation | 2.0×10⁻³ kg·m² | design value |
| J_b (body), printed design | 5.17×10⁻⁴ kg·m² | CAD mass model, with steel nuts in the wheel |
| J_w (flywheel, as built) | 1.0×10⁻⁵ kg·m² | weighed on a digital scale, measured with Vernier calipers |

## Controller Design
| Controller | Parameters | Achieved PM |
|---|---|---|
| PD | K_p=0.01633, K_d=0.008 | 65.2° at 4.41 rad/s |
| Lead | z=1.608, p=22.39, K=0.269 | 60.0° at 6.00 rad/s (exact) |

The lead compensator is the practical version of the PD: its gain flattens at
high frequency instead of growing without bound, which keeps gyro noise out of
the motor command.

## Simulation Results
| Design | Rise (s) | Settle (s) | Overshoot | Disturbance SS error |
|---|---|---|---|---|
| PD (raw) | 0.297 | 1.709 | 21.0% | 7.02° |
| PD + prefilter | 0.745 | 2.094 | 4.6% | 7.02° |
| Lead (raw) | 0.197 | 1.614 | 18.8% | 5.94° |
| **Lead + prefilter (final)** | 0.980 | 1.797 | **0.0%** | **5.94°** |

**Key finding:** raw PD and lead step responses overshoot more than 2nd-order
theory predicts, because the closed-loop reference transfer function inherits
the controller's own zero. A 2-DOF reference prefilter fixes this. It only
touches the reference path, so stability margins and disturbance rejection
are unchanged.

| Step response | Disturbance rejection |
|---|---|
| ![Step response](docs/step_response_prefiltered.png) | ![Disturbance rejection](docs/disturbance_rejection.png) |

More plots (Bode, root locus, Nyquist, damping effect) are in [`docs/`](docs/).

## Hardware
| Part | Details |
|---|---|
| Microcontroller | Arduino Nano (ATmega328P) |
| IMU | MPU-6050 |
| Motor driver | DRV8833 |
| Reaction wheel motor | N20 gear motor with a 3D printed PLA flywheel (nut pockets left empty) |
| Bearing | Lazy susan, 96 × 96 × 8 mm, 55 mm center opening |
| Power | 2 × 18650 (2S) for the motor, USB for the Nano |
| Structure | 3D printed in PLA, parametric OpenSCAD |


Wiring: [`hardware/Schematic/`](hardware/Schematic/)

<img width="1868" height="1136" alt="adcs1_pin_diagram" src="https://github.com/user-attachments/assets/064150c6-16b8-4464-9491-d12e8646276e" />


### 3D designs
All mechanical parts are written in OpenSCAD, so every dimension is a
parameter.

## Firmware
Arduino code in [`firmware/adcs1_firmware_demo.ino`](firmware/adcs1_firmware_demo.ino). It reads
the MPU-6050 gyro, integrates the rate to get the angle, runs a PD loop with a
reference prefilter at 200 Hz and drives the wheel through the DRV8833.

The pin map, control law, safety limits and first-run steps are in the comment at
the top of the sketch. It uses only `Wire` and `EEPROM`, which come with the
Arduino IDE.

## Hardware Results
Read from the Nano's Serial Monitor while demonstrating the platform.

| 10° step | Simulation (lead + prefilter) | Hardware (PD + prefilter firmware) |
|---|---|---|
| Overshoot | 0.0% | 0.8% |
| Settling time | 1.80 s | 2.10 s |

The platform was also pushed by hand to show disturbance rejection. The push was
not measured, so it is not compared with the 2 mN·m disturbance used in simulation.

## Repo layout
```
analysis/     plant modeling, PD and lead design, Bode / root locus / Nyquist
sim/          closed-loop simulation, step response, disturbance rejection
firmware/     Arduino sketch
hardware/     3D model files and pin diagram
docs/         report, generated plots, photos and demo media
```

## Setup

### Python (analysis and simulation), WSL/Linux
```bash
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
cd analysis && python controller_design.py
cd ../sim && python step_and_disturbance.py
```
Run each script from its own folder. Plots are saved to `docs/`.

### Firmware
1. Open `firmware/adcs1_firmware_demo.ino` in the Arduino IDE.
2. Select Arduino Nano and its port, then upload.
3. Open the Serial Monitor at 115200 baud and send `h` for the command list.

## Docs
- [Project report](docs/ADCS1_Report_Group20.pdf)
- [Plots](docs/)
- [Photos and demo media](https://drive.google.com/file/d/1wtIBcwjpKxcyAmiBpySV5_8BWWvSLD9M/view?usp=sharing)

## Team
- Kartikey Tiwari (24ECE1020)
- Kathan Kuchekar (24ECE1022)
- Mayuresh Nalavade (24ECE1053)

Instructor: Pragati Patel
