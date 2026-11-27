# Solar PV Power Converter System

**UNSW ELEC4123 — Design Proficiency | 2026**

`Power Electronics` `Embedded Systems` `Control Systems` `MATLAB/Simulink` `Arduino` `C++`

## Project Overview

Design, simulation and hardware implementation of a dual-load photovoltaic (PV) power conversion system capable of operating under varying irradiance and load conditions.

The system uses two independently controlled DC–DC converters connected to a shared solar panel, supporting fixed-voltage regulation and maximum power point tracking (MPPT).

The project covers the complete engineering development process, from converter topology selection and component sizing to numerical simulation, embedded control implementation, hardware prototyping and experimental validation.

## System Architecture

The system consists of two independently controlled power converters:

| Subsystem | Topology | Operating Mode |
|---|---|---|
| Load 1 | Two-switch non-inverting buck-boost | Fixed 10 V / MPPT |
| Load 2 | Buck converter | Fixed 5 V |
| Protection | Hardware and software protection | Voltage limiting |

The dual-converter architecture allows Load 1 to operate in either fixed-voltage or MPPT mode while Load 2 maintains its regulated 5 V output.

## Key Features

- Dual-mode DC–DC power conversion.
- Closed-loop PI voltage regulation with anti-windup protection.
- Five-state, coarse-to-fine MPPT algorithm.
- Feed-forward duty-cycle estimation for MPPT retracking.
- MOSFET gate-driving and level-shifting circuitry.
- Shunt-based PV current sensing with signal amplification and filtering.
- Hardware and software voltage protection.
- Simulation and experimental verification under varying operating conditions.

## Hardware Design

The Load 1 converter uses a two-switch non-inverting buck-boost topology, selected after evaluating conventional buck and SEPIC alternatives.

| Component | Specification |
|---|---|
| High-side MOSFET | IRF9520 — P-channel |
| Low-side MOSFET | IRL3803 — N-channel |
| Gate driver | BD139 NPN transistor |
| Inductor | 320 mH |
| Output capacitor | 470 µF |
| Switching diodes | 1N5819 Schottky |
| Current sensing | 0.5 Ω shunt and LM324 amplifier |

The topology enables buck operation for fixed-voltage regulation and boost operation for MPPT without requiring two separately cascaded converters.

## Control Strategies

### Fixed-Voltage Regulation

A discrete-time proportional-integral (PI) controller adjusts the MOSFET PWM duty cycle to maintain a regulated 10 V output.

| Parameter | Value |
|---|---:|
| Reference voltage | 10 V |
| Proportional gain | 0.01 |
| Integral gain | 0.2 |
| Hardware PWM frequency | 976.56 Hz |

Duty-cycle saturation and integrator clamping are implemented to prevent integral windup.

### Maximum Power Point Tracking

A modified Perturb and Observe (P&O) algorithm uses a five-state, three-point search strategy to maximise power extraction from the photovoltaic panel.

The algorithm incorporates:

- Coarse searching for rapid convergence.
- Fine searching for improved tracking precision.
- A hold state to reduce unnecessary perturbations.
- Automatic disturbance detection and retracking.
- Feed-forward duty-cycle estimation.

| Parameter | Value |
|---|---:|
| Coarse duty-cycle step | 0.03 |
| Fine duty-cycle step | 0.01 |
| Sampling interval | 100 ms |
| PWM frequency | 7.81 kHz |
| Duty-cycle range | 0–27% |

## Simulation Results

The integrated system was modelled in MATLAB/Simulink under three irradiance conditions.

### Fixed-Voltage Mode

| Irradiance | Load 1 Output | Load 2 Output |
|---|---:|---:|
| 1000 W/m² | 10.000 V | 5.000 V |
| 700 W/m² | 10.000 V | 5.000 V |
| 30 W/m² | 10.000 V | 5.000 V |

### MPPT Mode

| Irradiance | Extracted PV Power | MPP Tracking Ratio |
|---|---:|---:|
| 1000 W/m² | 10.1258 W | 99.19% |
| 700 W/m² | 7.1667 W | 99.99% |
| 30 W/m² | 0.2663 W | 95.91% |

The tracking ratios represent simulated PV power extraction relative to the simulated maximum power point, rather than converter efficiency or measured hardware tracking efficiency.

## Experimental Validation

The physical system was assembled and tested with both loads connected simultaneously.

| Load 2 Resistance | Load 1 Output | Load 2 Output |
|---|---:|---:|
| 1 kΩ | 10.003 V | 4.998 V |
| 5 kΩ | 9.994 V | 4.998 V |
| 10 kΩ | 9.996 V | 4.997 V |

**Key experimental outcomes:**

- Maximum mean output voltage deviation below 7 mV during fixed-voltage testing.
- Measured settling times between 1.25 and 1.45 seconds.
- Stable simultaneous operation of both converters.
- Automatic MPPT retracking following disturbances.
- Continued 5 V regulation of Load 2 during MPPT operation.

Hardware MPPT tracking efficiency was not quantified because an independently measured maximum power point was unavailable.

## My Contributions

My primary responsibility was the design, implementation and verification of the Load 1 power converter and MPPT controller.

- Evaluation and comparison of DC–DC converter topologies.
- Power-stage design and passive component sizing.
- MATLAB/Simulink modelling and performance analysis.
- MOSFET gate-driving circuit design.
- PV current sensing and sensor calibration.
- Arduino-based PI voltage controller development and tuning.
- Development of the five-state MPPT algorithm.
- Implementation of feed-forward duty-cycle estimation.
- Hardware debugging and oscilloscope-based measurements.
- Collaborative system integration and experimental testing.

## Technologies and Tools

| Area | Tools and Technologies |
|---|---|
| Simulation | MATLAB, Simulink |
| Embedded programming | Arduino, C/C++ |
| Data analysis | MATLAB, Python |
| Power electronics | MOSFETs, DC–DC converters, Schottky diodes |
| Control systems | PI control, PWM, MPPT |
| Hardware testing | Digital oscilloscope, multimeter |

## Repository Contents

- `simulation/` — MATLAB scripts and Simulink models.
- `firmware/` — Arduino controller implementations.
- `testing/` — Test files and performance analysis.
- `hardware/` — Circuit schematics and hardware documentation.
- `docs/` — Project report.
- `images/` — Prototype photographs and experimental waveforms.

## Project Documentation

[Read the full project report (PDF)](docs/Final-Report.pdf)

The report contains detailed design calculations, component selection justifications, controller implementations, experimental waveforms and requirements verification.

## Contributors

Developed as part of UNSW ELEC4123 — Design Proficiency (2026).

| Contributor | Responsibilities | Contact |
|---|---|---|
| Hei Leong Leo Ng | Load 1 converter, PI control and MPPT | [Email](mailto:z5483691@ad.unsw.edu.au) |
| Vu Hung (Kevin) Nguyen | Load 2 converter and voltage regulation | [Email](mailto:z5477506@ad.unsw.edu.au) |
| Haowen Li | Hardware and software protection | [Email](mailto:z5594850@ad.unsw.edu.au) |

System integration, hardware debugging and experimental 
validation were conducted collaboratively by all team members.
