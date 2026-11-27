<div align="center">

# Furuta Pendulum

**A rotary inverted pendulum built from scratch: a hobby gearmotor, two magnetic encoders and a TM4C123 LaunchPad, controlled by an energy-based swing-up and a 1 kHz discrete LQR.**

`TM4C123GH6PM` · `BTS7960 H-bridge` · `2 × AS5600` · `12 V gearmotor` · `MATLAB R2020b` · `C / TivaWare`

<img src="docs/images/rig.jpg" width="420" alt="The Furuta pendulum rig: 3D-printed base and arm, pendulum on a bearing-mounted axle, TM4C123 LaunchPad and BTS7960 driver">
<img src="matlab/report/figs/sketch_light.png" width="300" alt="Furuta pendulum sketch: arm angle theta, pendulum angle alpha">

<sub>The rig (left) and the coordinates used everywhere (right).</sub>

</div>

---

## What this is

A Furuta pendulum is a pendulum hinged to the tip of an arm that a motor swings around in a horizontal circle. Hanging down, it is boring. Upright, it is unstable: it falls over in about 80 ms unless the motor keeps moving the arm underneath it. This is the rotary cousin of balancing a broom on your hand.

This repo has the whole build:

| | |
|---|---|
| **Mechanical** | 3D-printed base and arm (SolidWorks parts included), geometry, masses and inertias → [`mechanical/`](mechanical/) |
| **Hardware** | part choices and why, full wiring with grounding, power budget → [`hardware/`](hardware/) |
| **Motor ID** | 7 bench tests on the bare gearmotor → R, Kt, Ke, friction, inertia → [`docs/02_motor_characterisation.md`](docs/02_motor_characterisation.md) |
| **Theory** | Lagrange equations of motion, linearisation, LQR, energy swing-up, with derivations → [`docs/01_theory.md`](docs/01_theory.md) |
| **Simulation** | nonlinear model with friction, quantisation, sensor lag and ±12 V limit; robustness sweeps → [`matlab/`](matlab/) |
| **Firmware** | 1 kHz control loop: dual I2C encoders, swing-up → LQR hand-over, safety limits, CSV logging → [`firmware/`](firmware/) |
| **Debugging log** | every problem that cost us time and how we got past it → [`docs/04_problems_and_fixes.md`](docs/04_problems_and_fixes.md) |
| **Results** | simulation results, and rig results so far → [`docs/05_results.md`](docs/05_results.md) |

## Status

| Stage | State |
|---|---|
| Motor characterisation (bench) | ✅ done: 7 tests, parameters below |
| Mechanical model + equations of motion | ✅ done, symbolically cross-checked to 1e-15 |
| LQR design + nonlinear simulation | ✅ done: balances in every robustness case |
| Swing-up design + simulation | ✅ done: 17 of 18 friction/inertia cases swing up and catch |
| Rig assembly + encoders + sign checks | ✅ done: both angles read at 1 kHz, signs found with the jog test |
| Firmware v3.1 (swing-up + LQR) | ✅ built and flashed |
| **Balancing on the real rig** | 🔧 **in progress**: pendulum-encoder wiring through the moving arm is being made reliable |

> Real-rig balance and swing-up results will be added to [`docs/05_results.md`](docs/05_results.md) as they come in. Nothing in this repo marked "simulation" was measured on the rig, and nothing marked "rig" was simulated.

## Headline numbers

| | |
|---|---|
| Unstable open-loop pole | **+12.1 rad/s** (time constant 82 ms) |
| Control rate | **1 kHz**, 20 ms velocity window |
| LQR gain | **K = [−15.05, −193.56, −7.07, −11.36]** V/rad, V/(rad/s) |
| Closed-loop poles | −2.64 ± 2.32j (arm), −64.5 ± 41.0j (pendulum) |
| Simulated balance | **0.24° RMS** pendulum error with every rig effect included; 0.11° with friction feed-forward |
| Largest catch angle (sim) | **31°** from upright |
| Swing-up (sim) | upright in **0.6–9 s**, arm stays within **±117°** (limit ±135°) |
| Motor torque constant | Kt = **0.127 N·m/A** (19-point torque test, R² 0.98) |
| Back-EMF constant | Ke = **0.281 V·s/rad** (R² 0.999) |
| Stall torque @ 12 V | **≈ 81 mN·m** |

<p align="center">
<img src="matlab/report/figs/balance.png" width="49%" alt="Simulated balance from a 5 degree start">
<img src="matlab/figs/swingup.png" width="49%" alt="Simulated swing-up and LQR catch">
</p>
<p align="center"><sub>Left: LQR balance from a 5° start, ideal vs realistic model. Right: adaptive energy swing-up handing over to LQR at 165° (simulation, τc = 25 mN·m).</sub></p>

## System at a glance

```
                 USB (UART0, 115200)                     12 V supply
   PC / PuTTY  <---------------------->  TM4C123  ----PWM 20 kHz---->  BTS7960  ---->  12 V gearmotor
   CSV logging                           LaunchPad   PB6/PB7, EN PE3/PE4   H-bridge          |
                                         80 MHz M4F                                         arm (theta)
                                            |  I2C0 PB2/PB3  ---------------  AS5600 #1 (arm, on motor shaft)
                                            |  I2C1 PA6/PA7  ---------------  AS5600 #2 (pendulum pivot, rides on arm)
                                         1 kHz loop: read both encoders -> estimate -> swing-up or LQR -> PWM
```

Both AS5600s have the same fixed I2C address (0x36), so each one gets its own I2C peripheral. No multiplexer needed, and both are read in parallel every millisecond.

## The control strategy in one paragraph

Press **E**. The firmware zeroes both angles with the pendulum hanging, then **pumps energy** into the pendulum. The arm is driven to ±A in step with the swing (θ_ref = −A·sign(α̇·cos α)), and A grows by 8° every half-swing that fails to climb higher. An energy term throttles the pumping as the pendulum nears the upright energy, so it arrives slowly. When the pendulum is within **15° of upright** and slow enough (|α̇| ≤ 6 rad/s), the **LQR takes over** (u = −Kx). The arm reference then ramps back to centre at 0.3 rad/s. If the pendulum falls past 30°, it re-swings. If the arm ever hits **±135°**, the motor brakes and everything stops. Derivations are in [`docs/01_theory.md`](docs/01_theory.md); the code walkthrough is in [`docs/03_implementation.md`](docs/03_implementation.md).

## Quick start

1. **Wire it** per [`hardware/README.md`](hardware/README.md) (read the grounding section).
2. **Build** in Code Composer Studio: TM4C123GH6PM project, TivaWare 2.2.0.295, and [`firmware/furuta_swingup_v3.1.c`](firmware/furuta_swingup_v3.1.c) as `main.c`. Details in [`firmware/README.md`](firmware/README.md).
3. **Open PuTTY** on the LaunchPad's virtual COM port at 115200 8N1, with session logging to a `.csv`.
4. Arm centred, pendulum hanging still:

| Key | Action |
|---|---|
| **E** | start: auto-zero → swing-up → LQR |
| **L** | logging on/off (CSV at 100 Hz) |
| **S** / space | stop (motor off) |
| B | hand-catch mode: lift the pendulum by hand and LQR engages near upright |
| F | friction feed-forward on/off |
| J | jog test: finds breakaway voltage and arm sign |
| W / I / P | watch angles / sensor health / status |
| Z | zero angles |
| 1 / 2 | flip arm / pendulum sign |

5. **Re-design** (optional): edit `matlab/furuta_params.m`, run `design_lqr`, then `sim_balance` and `sim_swing_adapt`, and paste the new gains from `lqr_gains.h` into the firmware.

## Repo layout

```
furuta-pendulum/
├── firmware/                 TM4C123 C code (CCS + TivaWare)
│   ├── furuta_swingup_v3.1.c   main controller (swing-up + LQR) - what runs on the rig
│   ├── tests/                  bring-up programs: motor, encoders, rig check, data logger
│   ├── archive/                balance-only v3.0
│   └── ccs_project/            startup file + linker script
├── matlab/                   model, LQR design, simulations, report generator
│   ├── furuta_params.m         every physical parameter, with its source
│   ├── furuta_dynamics.m       nonlinear equations of motion
│   ├── derive_eom_check.m      independent symbolic derivation (cross-check)
│   ├── design_lqr.m            discrete LQR -> lqr_gains.h
│   ├── sim_balance.m           balance sim + robustness grid
│   ├── sim_swing_adapt.m       swing-up sim (the law in the firmware)
│   ├── sim_results.txt         all simulation output
│   └── report/                 figure + slide-deck generator
├── hardware/                 BOM, part selection, wiring, grounding
├── mechanical/               geometry, mass properties, CAD
├── data/bench/               raw motor test logs (torque, Test A, C, D)
└── docs/                     theory, motor ID, implementation, problems, results, references
```

## Docs

1. [Theory and derivations](docs/01_theory.md): Lagrangian model, linearisation, LQR, Bryson weights, energy swing-up
2. [Motor characterisation](docs/02_motor_characterisation.md): test methods, curves, fitted parameters
3. [Implementation](docs/03_implementation.md): firmware architecture, state machine, estimators, safety
4. [Problems and fixes](docs/04_problems_and_fixes.md): what broke and how we fixed it
5. [Results](docs/05_results.md): simulation, rig bring-up, and what is still pending
6. [References](docs/references.md): papers, datasheets, books
7. [Progress report slides (.pptx)](docs/Furuta_Pendulum_Progress_Report.pptx)

## License

MIT, see [LICENSE](LICENSE).
