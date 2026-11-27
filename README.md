# Solar PV Power Converter System

**UNSW ELEC4123 — Design Proficiency | 2026**

`Power Electronics` `Embedded Systems` `Control Systems` `MATLAB/Simulink` `Arduino` `C++`

## Project Overview

Design, simulation and hardware implementation of a dual-load photovoltaic (PV) power conversion system capable of operating under varying irradiance and load conditions.

The system uses two independently controlled DC–DC converters connected to a shared solar panel, supporting fixed-voltage regulation and maximum power point tracking (MPPT).

The project covers the complete engineering development process, from converter topology selection and component sizing to numerical simulation, embedded control implementation, hardware prototyping, system integration and experimental validation.

## System Architecture

The system consists of two independently controlled power converters and an integrated protection system.

| Subsystem | Topology | Operating Mode |
|---|---|---|
| Load 1 | Two-switch non-inverting buck-boost converter | Fixed 10 V / MPPT |
| Load 2 | Buck converter | Fixed 5 V |
| Protection | Hardware and software protection | Voltage limiting |

The dual-converter architecture allows Load 1 to operate in either fixed-voltage or MPPT mode while Load 2 maintains its regulated 5 V output.

Both converters share the same photovoltaic source, requiring consideration of source-side interactions, control stability and power availability during simultaneous operation.

## Key Features

- Dual-mode DC–DC power conversion.
- Independent 10 V and 5 V voltage regulation.
- Closed-loop PI control with anti-windup implementation.
- Five-state, coarse-to-fine MPPT algorithm.
- Feed-forward duty-cycle estimation for MPPT retracking.
- MOSFET gate-driving and level-shifting circuitry.
- Shunt-based PV current sensing with signal amplification and filtering.
- Hardware and software overvoltage protection.
- Integrated MATLAB/Simulink modelling.
- Experimental verification under varying operating conditions.

## Hardware Design

### Load 1 — Two-Switch Buck-Boost Converter

A two-switch non-inverting buck-boost topology was selected after evaluating conventional buck and SEPIC alternatives.

The topology enables buck operation for fixed-voltage regulation and boost operation for MPPT without requiring two separately cascaded converters.

| Component | Specification |
|---|---|
| High-side MOSFET (M1) | IRF9520 — P-channel |
| Low-side MOSFET (M2) | IRL3803 — N-channel |
| Gate driver | BD139 NPN transistor |
| Inductor | 320 mH |
| Output capacitor | 470 µF |
| Switching diodes | 1N5819 Schottky |
| Current sensing | 0.5 Ω shunt and LM324 amplifier |

The operating mode is selected through the switching configuration of the two MOSFETs.

| Operating Mode | M1 | M2 |
|---|---|---|
| Fixed-voltage regulation | PWM | OFF |
| MPPT | ON | PWM |

### Load 2 — Buck Converter

A single-switch buck converter was implemented to maintain a regulated 5 V output during both fixed-voltage and MPPT operation of Load 1.

Component selection considered voltage ripple, inductor current ripple, transient response and the interaction between both converters.

| Component | Specification |
|---|---|
| MOSFET | IRF9520 — P-channel |
| Inductor | 320 mH |
| Input capacitor | 470 µF |
| Output capacitor | 100 µF |
| Freewheeling diode | 1N5819 Schottky |
| Controller | Arduino Mega 2560 |

The converter operates independently through closed-loop voltage feedback, maintaining its output despite changes in the shared PV supply.

### Power Protection

Hardware and software protection mechanisms were incorporated to limit excessive output voltage and improve system reliability.

The protection system includes:

- Resistor and Zener diode voltage-limiting circuitry.
- Microcontroller feedback and protection circuitry.
- PWM duty-cycle limits.
- PI controller integrator clamping.
- Software overvoltage detection and recovery for Load 2.

The hardware protection circuit was evaluated using LTspice alongside the software protection implemented within the Arduino controllers.

## Control Strategies

### Fixed-Voltage Regulation

Discrete-time proportional-integral (PI) controllers adjust the MOSFET PWM duty cycles to maintain the respective 10 V and 5 V output references.

The controllers operate independently, allowing simultaneous voltage regulation from the shared photovoltaic supply.

**Load 1 controller parameters:**

| Parameter | Value |
|---|---:|
| Reference voltage | 10 V |
| Proportional gain | 0.01 |
| Integral gain | 0.2 |
| Hardware PWM frequency | 976.56 Hz |

Duty-cycle saturation and integrator clamping are implemented to prevent integral windup.

Load 2 continues its independent 5 V regulation during both operating modes of Load 1.

### Maximum Power Point Tracking (MPPT)

A modified Perturb and Observe (P&O) algorithm uses a five-state, three-point search strategy to maximise power extraction from the photovoltaic panel.

The algorithm incorporates:

- Coarse searching for rapid convergence.
- Fine searching for improved tracking precision.
- Three-point power comparison to determine search direction.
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
| Retracking threshold | 5% |
| Power-drop threshold | 20% |

The feed-forward mechanism estimates a new operating duty cycle following a disturbance, reducing the initial search required to approach the maximum power point.

## Simulation Results

The complete dual-load system was modelled within an integrated MATLAB/Simulink model and evaluated under three irradiance conditions.

Simulation was used to assess voltage regulation, current and voltage ripple, transient response and MPPT performance before hardware implementation.

### Fixed-Voltage Mode

| Irradiance | Load 1 Resistance | Load 1 Output | Load 2 Output |
|---|---:|---:|---:|
| 1000 W/m² | 50 Ω | 10.000 V | 5.000 V |
| 700 W/m² | 50 Ω | 10.000 V | 5.000 V |
| 30 W/m² | 1 kΩ | 10.000 V | 5.000 V |

Both converters maintained their respective voltage references across the simulated operating conditions.

### MPPT Mode

| Irradiance | Extracted PV Power | Reference MPP | MPP Tracking Ratio |
|---|---:|---:|---:|
| 1000 W/m² | 10.1258 W | 10.2080 W | 99.19% |
| 700 W/m² | 7.1667 W | 7.1678 W | 99.99% |
| 30 W/m² | 0.2663 W | 0.2777 W | 95.91% |

The tracking ratios represent simulated PV power extraction relative to the simulated maximum power point, rather than converter efficiency or measured hardware tracking efficiency.

Load 2 maintained approximately 5 V throughout the simulated MPPT conditions.

## Experimental Validation

The physical system was assembled, integrated and tested with both loads connected simultaneously.

Experimental measurements were conducted to evaluate voltage regulation, transient response, switching behaviour, ripple and MPPT performance.

### Fixed-Voltage Performance

| Load 2 Resistance | Load 1 Output | Load 2 Output |
|---|---:|---:|
| 1 kΩ | 10.003 V | 4.998 V |
| 5 kΩ | 9.994 V | 4.998 V |
| 10 kΩ | 9.996 V | 4.997 V |

Both converters maintained stable output voltages across the tested load conditions.

### MPPT Performance

| Load 2 Resistance | PV Voltage | Extracted PV Power | Load 2 Output |
|---|---:|---:|---:|
| 1 kΩ | 17.894 V | 0.434 W | 4.999 V |
| 2 kΩ | 17.159 V | 0.386 W | 5.005 V |
| 4.7 kΩ | 17.284 V | 0.459 W | 4.997 V |
| 10 kΩ | 17.721 V | 0.378 W | 4.996 V |

The MPPT controller demonstrated power extraction across different load conditions while Load 2 maintained its regulated 5 V output.

Hardware MPPT tracking efficiency was not quantified because an independently measured maximum power point was unavailable.

### Key Experimental Outcomes

- Maximum mean output voltage deviation below 7 mV during fixed-voltage testing.
- Measured settling times between 1.25 and 1.45 seconds.
- Stable simultaneous operation of both converters.
- Automatic MPPT retracking following disturbances.
- Continued 5 V regulation of Load 2 during MPPT operation.

Detailed experimental waveforms, measurements and requirements verification are provided in the project report.

## Technologies and Tools

| Area | Tools and Technologies |
|---|---|
| System simulation | MATLAB, Simulink |
| Circuit simulation | LTspice |
| Embedded programming | Arduino, C/C++ |
| Data analysis | MATLAB, Python |
| Power electronics | MOSFETs, DC–DC converters, Schottky diodes |
| Control systems | PI control, PWM, MPPT |
| Hardware testing | Digital oscilloscope, multimeter |

## Repository Contents

| Directory | Description |
|---|---|
| `simulation/` | Integrated MATLAB/Simulink system model |
| `firmware/` | Arduino controller implementations |
| `testing/` | Test files, measurement data and performance analysis |
| `docs/` | Engineering project report |
| `images/` | Circuit diagrams, prototype photographs and experimental waveforms |

## Project Documentation

[Read the full project report (PDF)](docs/Final-Report.pdf)

The report provides detailed documentation of:

- System requirements and design specifications.
- Converter topology selection and design justification.
- Component sizing and theoretical calculations.
- Circuit design and hardware implementation.
- Embedded controller development.
- Simulation and experimental results.
- Risk mitigation and requirements verification.

## Contributors

Developed collaboratively as Team KLT for UNSW ELEC4123 — Design Proficiency (2026).

### Hei Leong Leo Ng

**Load 1 Power Converter and MPPT**

[Contact via Email](mailto:z5483691@ad.unsw.edu.au)

- DC–DC converter topology evaluation and selection.
- Load 1 power-stage design and component sizing.
- MOSFET gate-driving circuitry.
- PV current sensing and sensor calibration.
- PI voltage controller development and tuning.
- Five-state MPPT algorithm development.
- Feed-forward duty-cycle estimation.
- MATLAB/Simulink modelling and performance analysis.

### Vu Hung (Kevin) Nguyen

**Load 2 Power Converter and Voltage Regulation**

[Contact via Email](mailto:z5477506@ad.unsw.edu.au)

- Load 2 buck converter design and implementation.
- Power-stage component selection and sizing.
- MOSFET gate-driving and level-shifting circuitry.
- Voltage feedback and microcontroller protection circuitry.
- Closed-loop 5 V voltage regulation.
- Load 2 controller implementation and tuning.
- Converter testing and performance verification.

### Haowen Li

**Power Protection System**

[Contact via Email](mailto:z5594850@ad.unsw.edu.au)

- Power protection circuit design and implementation.
- Protection circuit component selection.
- Hardware voltage-limiting circuitry.
- Software protection mechanisms.
- LTspice protection circuit simulation.
- Protection circuit testing and verification.

### Collaborative Contributions

- System architecture and design development.
- Hardware prototyping and assembly.
- Subsystem integration and troubleshooting.
- Experimental testing and performance evaluation.
- Technical documentation and engineering report preparation.

---

**UNSW Sydney | School of Electrical Engineering and Telecommunications | 2026**
