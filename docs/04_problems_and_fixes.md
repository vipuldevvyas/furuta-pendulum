# 4 · Problems and fixes

Most of the debugging time went into one thing: **reading two magnetic encoders reliably over I2C, next to a PWM motor, on a breadboard.** These are the problems that cost real time, in the order we hit them.

| # | Problem | Symptom | Root cause | Fix |
|---|---|---|---|---|
| 1 | **Encoder analog output dead** | AS5600 OUT pin stuck at ~3.2 V at every angle | output stage of that module (the chip itself was fine over I2C) | read the 12-bit RAW ANGLE register over I2C instead (firmware v2.3). This turned out better anyway: no ADC noise and no output config. |
| 2 | **I2C dropouts near the motor** | readings freeze mid-run at full speed; sometimes "not answering" after boot; 38 000 failed reads in one log | long jumper wires + PWM noise; a glitched transfer leaves the slave holding SDA low | 100 kHz bus, timeouts on every wait, automatic **bus recovery** (9 SCL clocks + STOP), LOST/BACK markers in the log, count re-sync (v2.4) |
| 3 | **Weak magnet field** | AGC pegged at 128, ML (magnet too weak) flag set | magnet too far from the chip and off-centre | re-centred on the shaft and closed the gap to ~1–2 mm. Rule: AGC should sit mid-range (~64 in 3.3 V mode). |
| 4 | **Two sensors, one address** | both AS5600s are fixed at 0x36 | the chip has no address pin | no multiplexer needed: the TM4C123 has 4 I2C modules, so the arm uses I2C0 and the pendulum I2C1, read in parallel (v2.5) |
| 5 | **Motor wouldn't move** | LEDs fine, no motion, no errors | BTS7960 logic powered from VBUS 5 V; the TM4C's 3.3 V outputs are only guaranteed ≥ 2.4 V high, which is marginal against a 5 V-supplied logic input | verified the enables and PWM pin by pin with a minimal test (`motor_simple.c`), then the full sequence (`motor_test.c`). Fallback if the margin bites: pull-ups to 5 V with open-drain outputs. |
| 6 | **No serial output at all** | PuTTY blank at every baud rate, even after reset | the Stellaris virtual COM port stopped passing data on one USB port | moved to a different USB port |
| 7 | **Both sensors "no reply"** | I2C probe fails on both buses | sensor VCC sagging to 2.5–2.9 V: long thin wires, breadboard contact resistance, a shared rail; the AS5600 needs ≥ 3.0 V | short direct 3.3 V and GND wires to each sensor, 10 µF + 100 µF right at the sensor pins → 3.0–3.3 V |
| 8 | **A damaged encoder** | SDA measured 1.6 kΩ to GND; the chip clamped the bus | not pinned down (over-voltage or a wiring slip during debugging are the suspects) | replaced the module. Lesson: measure pin-to-GND resistance of a suspect module before blaming firmware. |
| 9 | **SCL path open** | sensor SCL at 3 V but PB2 at 0.5–1 V | bad breadboard contact / broken jumper between the two | swapped SDA ↔ SCL to show the fault followed the wire, then replaced that jumper |
| 10 | **Arm sign / pendulum sign** | a wrong sign makes the LQR push the wrong way | wiring and magnet orientation are arbitrary | built-in tests: **J** (jog) measures which way +V turns the arm, **W** (watch) + tipping by hand checks the pendulum. Result: arm +1, pendulum −1. |
| 11 | **Jog didn't move at 3 V** | "moved 0" | the assembled arm needs 4.6–6.5 V to break away (+) and 3.5 V (−), 2–4× the bare motor | jog now ramps 1 → 8 V at 10 V/s and reports the breakaway voltage |
| 12 | **Swing-up laws that failed in simulation** | fixed-amplitude and voltage-pump laws either stall below 160° or overshoot | arm friction on the real rig is uncertain by ~3×; no fixed setting works at both ends | **adaptive amplitude** (grows each half-swing that doesn't climb) + **energy taper** near upright (F_E = 0.08, E_off = 0.03). 17/18 friction/inertia cases succeed. |
| 13 | **Velocity noise vs lag** | 5 ms differencing → ±3.5 V chatter from one encoder count | 0.088° quantisation divided by a short window | 20 ms window: 0.87 V per count, 10 ms lag, balance unaffected in simulation |
| 14 | **Test A speeds below the model** | loaded speeds 9–11 rad/s under prediction | not yet known (supply sag is the main suspect); no current/voltage readings were taken | model keeps the self-consistent Test C values. Test A will be redone with meters. |
| 15 | **Pendulum encoder drops out on the rig** *(open)* | "pendulum encoder not answering" after arm motion | its four wires cross the rotating arm and flex every swing | single continuous wires, twisted pairs, strain relief at the sensor, a slack loop at the base. The ±135° arm limit also exists to protect these wires. |

## Debugging rules we learned the hard way

1. **Measure at the chip, not at the supply.** 3.3 V at the LaunchPad meant 2.6 V at the sensor.
2. **Make dropouts visible.** LOST/BACK lines in the log turned "it sometimes glitches" into data.
3. **Never let a bus hang the control loop.** Every I2C wait has a timeout.
4. **One minimal test per subsystem.** `motor_simple.c`, `encoder_test.c` and `rig_test.c` each isolate one thing.
5. **Check signs on the rig with the motor gentle, before closing any loop.**
6. **Design for the parameter you're least sure of.** The robustness grids over J_m and τ_c are why the controller should survive the real arm.
