# Automated Control System for Wet-Process Cement Production

**Modicon M340 PLC | EcoStruxure Control Expert | MATLAB/Simulink | AutoCAD | Team project, 2026**

**Author:** Zhaksylyk K.

An end-to-end automation project for a wet-process cement production line, centred on the **slurry preparation unit**: the slurry density in tank TK-101 is set by the process water supplied through the proportional valve **FCV-102**. The project follows the path of a real automation job, from the description of the technology and engineering drawings to valve modeling, regulator design, equipment selection and a **tested PLC program with a two-level operator HMI**.

> **Scope:** the control program runs in the Control Expert PLC simulator, and the plant (valve, tank, kiln, raw-material line) is simulated inside the same program. No physical hardware was used.

[![Demo preview: the operator screens at runtime](docs/demo-preview.gif)](media/demo.mp4)

*Runtime preview. [Full demo video (6:43)](media/demo.mp4)*

![Level 1 operator screen during the automatic cycle](docs/images/hmi-level1-auto-discharge.png)

## Objective

Design the control system end to end:

1. describe the technology and define the control object;
2. model the valve and design a regulator for it;
3. select real industrial equipment;
4. implement and test the control program on a PLC, with AUTO and MANUAL modes and two linked operator screens.

## My contribution

This was a four-person team project. My part:

**Process description, control object and drawings**
- described the wet cement process: structural scheme, process block diagram, operating parameters, and the equipment and instrument lists with ANSI/ISA-5.1 tags;
- defined the control object (slurry mixer TK-101 with valve FCV-102), its input, output and disturbance variables;
- drew the engineering drawings in AutoCAD: the functional automation scheme (P&ID), the scheme of the complex of technical equipment (CTE) and the electrical control circuit of the motor.

**PLC program and operator interface**
- designed the program structure: ten Structured Text sections in a 10 ms periodic task, about 170 variables and a fixed `%M` / `%MW` address map ready for Modbus SCADA;
- implemented the discrete state-space model of the valve and the PID regulator with anti-windup, bumpless AUTO / MANUAL transfer and tight shut-off;
- programmed the automatic batch cycle with a mass-balance water calculation that corrects itself after every batch;
- wrote the kiln start / stop sequence (TON timers), the interlocks and the alarms;
- built both HMI screens, a process overview and a regulator faceplate with a real-time SP / PV / OUT trend;
- tested 12 scenarios.

The mathematical model analysis, the PID tuning (`matlab/`) and the equipment selection were done by my teammates.

## Project stages

| Stage | What was done |
|---|---|
| 1. Process description | Structural scheme, block diagram and parameters of the wet process: feeders, crusher, wet autogenous mill, ball mill, slurry basin TK-101, rotary kiln, clinker cooler |
| 2. Control object | Slurry mixer TK-101: manipulated variable is the valve FCV-102 opening, controlled variable is the slurry density (1600 kg/m³) |
| 3. Mathematical model | Third-order linear model of the proportional valve (coil voltage to spool displacement), checked in MATLAB for stability, controllability and observability |
| 4. Regulator synthesis | P, PI, PD and PID compared; relay-feedback and Ziegler-Nichols tuning; final PID selected against rise-time, settling-time, overshoot and stability-margin requirements |
| 5. Equipment selection | Schneider Electric Modicon M340 platform with I/O modules, network, sensors, actuators and a touch panel; about **40 600 EUR** without VAT |
| 6. Program realization | PLC program and operator screens in EcoStruxure Control Expert, tested in the simulator |

![Functional automation scheme (P&ID)](docs/images/functional-automation-scheme.png)

## Regulator design (MATLAB / Simulink)

The valve model is a stable, controllable and observable third-order system, but too slow and inaccurate without feedback. The requirements for the closed loop were: rise time below 0.02 s, settling time below 0.05 s, overshoot below 5 %, gain margin of at least 6 dB and phase margin of at least 45°.

Neither the Ziegler-Nichols nor the relay-based initial settings met all requirements, so the relay-based PID was refined numerically. **Final regulator:**

| Kp | Ti | Td | Rise time | Settling time | Overshoot | Gain / phase margin |
|---|---|---|---|---|---|---|
| 4.79 V/mm | 0.021 s | 0.00416 s | 7.94 ms | 13.05 ms | 1.6 % | 19.56 dB / 54.34° |

The derivative action works on the measured displacement. The regulator also removes a constant input disturbance and keeps the transient requirements under a ±10 % change of the actuator gain without retuning.

| Tuning methods compared | Refined PID |
|---|---|
| ![Tuning methods comparison](docs/images/pid-tuning-methods-comparison.png) | ![Refined PID response](docs/images/pid-refined-response.png) |

<details>
<summary>More plots: relay-feedback test and gain variation</summary>

| Relay-feedback test | Gain variation of ±10 % |
|---|---|
| ![Relay-feedback test](docs/images/relay-feedback-test.png) | ![Gain variation](docs/images/gain-variation.png) |

</details>

> The regulator controls the **valve spool position**. The outer density loop was not closed; slurry density is held by the batch program (see below). Closing it is the natural next step.

## PLC program (Control Expert)

The program runs in a periodic task (10 ms period, 250 ms watchdog) and consists of ten Structured Text sections executed top to bottom every cycle, so a change in the alarm logic or in the batch sequence does not affect the regulator or the models.

| Section | Purpose |
|---|---|
| `S1_INIT` | Initial values and constants, safe cold state on reset |
| `S2_COMMANDS` | Simulation run / pause, emergency stop, line start / stop, AUTO / MANUAL, limits of operator entries |
| `S3_REGULATOR` | PID regulator ZIC-102 of the valve spool position |
| `S4_PLANT_MODEL` | Discrete state-space model of the valve FCV-102 |
| `S5_SCALING_ALARMS` | Conversion to engineering units |
| `S6_LINE_AUTO` | Start / stop sequences of the kiln and raw-material groups |
| `S7_MIXER_MODEL` | TK-101 device commands, interlocks and mass-balance model of the tank |
| `S8_ALARMS` | Process and regulator alarms, common alarm |
| `S9_HMI_ANIM` | Helper bits for the screen animation |
| `S10_BATCH_AUTO` | Automatic batch sequence (AUTO mode) |

Key solutions:

- **PID with anti-windup and bumpless transfer:** conditional integration stops the integral term at saturation, and in MANUAL the integral term tracks the output, so switching to AUTO causes no jump.
- **Tight shut-off:** the valve is forced closed on emergency stop, water limit or inflow trip, and a zero setpoint closes it completely.
- **Automatic batch cycle:** the quantity of water is calculated from a mass balance for the solids already in the tank, then the tank is filled, mixed until the density is within tolerance and discharged to the kiln. The water pre-stop is corrected after every batch.
- **Fixed address map:** program sections and screen objects use the same located variables, so an external SCADA could read the same `%M` / `%MW` addresses over Modbus TCP without changing the program.

![Batch sequence](docs/images/batch-sequence.png)

Source files are in [`plc/`](plc/): the Control Expert project (`.stu`), the exported source (`.xef`) and each program section as readable Structured Text in [`plc/st/`](plc/st/).

## Operator interface

Two linked screens built in the Operator Screens editor, with one PLC variable per animated object.

- **Level 1, process overview:** the whole line with live values, and a control panel with system run, production line, AUTO / MANUAL, kiln consumption and solids feed entries, regulator values and emergency stop.
- **Level 2, regulator:** tank TK-101 and valve FCV-102, a list of ten alarms and the ZIC-102 faceplate with a real-time SP / PV / OUT trend and bar graphs.

![Level 2 regulator screen](docs/images/hmi-level2-regulator.png)

<details>
<summary>More screens</summary>

| Level 1: AUTO, heat-up | Level 1: MANUAL |
|---|---|
| ![Level 1 heat-up](docs/images/hmi-level1-auto-heatup.png) | ![Level 1 manual](docs/images/hmi-level1-manual.png) |

| Level 2: alarms |
|---|
| ![Level 2 alarms](docs/images/hmi-level2-alarms.png) |

</details>

## Testing and results

Twelve scenarios were run through the operator screens and the animation table. All were confirmed, among them:

- initialization and simulation start, line start in AUTO, kiln steps and repeating batches;
- a setpoint step during the water charge (the response corresponds to the designed 13 ms settling time, shown about 200 times slower on screen);
- a 1 V disturbance: removed in AUTO, permanent offset in MANUAL;
- MANUAL limits and interlocks (water valve closes at 95 %, feeders stop at 98 %, agitator blocked at low level);
- an off-spec slurry discharge, which raised the density alarms;
- emergency stop and reset with no automatic restart;
- line stop and simulation stop during the heat-up.

**Outcome:** after LINE START the kiln reaches 1450 °C in about 35 s on the screen, and the unit produces batches of 95 m³ one after another with a density of 1598-1602 kg/m³ before discharge and no alarm in normal operation. When the tank held a dense residue after a manual test, the program increased the water of the batch and the batch again reached 1600 kg/m³.

## Equipment (summary)

Modicon M340 CPU (BMX P34 2020) with an X80 rack, discrete and analog I/O modules, managed Ethernet switches, weight transmitters, a Coriolis density / flow meter, flow, radar level and ratio-pyrometer sensors, a speed sensor, a ball valve with positioner, a Magelis 10.1" touch panel, power supply, UPS and safety relay. Estimated total: **about 40 600 EUR** without VAT, delivery and licences (prices collected in November 2026).

## Other drawings

<details>
<summary>Structural scheme, CTE scheme, motor circuit, code example</summary>

![Structural scheme](docs/images/structural-scheme.png)

![Scheme of the complex of technical equipment](docs/images/cte-scheme.png)

![Electrical control circuit of the motor](docs/images/motor-electrical-circuit.png)

![Structured Text: batch section in Control Expert](docs/images/st-batch-auto-code.png)

</details>

## Tools and technologies

Schneider Electric EcoStruxure Control Expert (Unity Pro XL), Modicon M340 BMX P34 2020, PLC simulator, Structured Text (IEC 61131-3), Operator Screens, animation tables, Modbus TCP addressing, MATLAB / Simulink, AutoCAD, ANSI/ISA-5.1.

## Repository structure

```
cement-production-control-system/
├── README.md
├── docs/
│   ├── demo-preview.gif
│   └── images/        # screenshots, plots and drawings
├── media/
│   └── demo.mp4       # runtime demo video
├── plc/
│   ├── sis6_fcv102.stu         # Control Expert project
│   ├── sis6_fcv102_export.xef  # exported project source
│   └── st/                     # the ten program sections as Structured Text
└── matlab/            # valve model, tuning scripts and Simulink models (team part)
```

To run the PLC project, open `plc/sis6_fcv102.stu` in EcoStruxure Control Expert (Unity Pro XL) and start the simulator. To rerun the regulator study, open the `matlab/` folder in MATLAB and run `sis4_main.m`.

## Context

Course project at Kazakh-British Technical University: *Automation of Standard Technological Processes and Manufacturing* (2026).
