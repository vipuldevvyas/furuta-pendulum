# Firmware

Target: **TM4C123GH6PM** (EK-TM4C123GXL LaunchPad), TI ARM compiler, TivaWare driverlib.

| File | What it is |
|---|---|
| [`furuta_swingup_v3.1.c`](furuta_swingup_v3.1.c) | **the controller.** Swing-up + LQR, E/L/S workflow. This is what runs on the rig. |
| [`tests/motor_simple.c`](tests/motor_simple.c) | smallest possible motor test: PB6 only, 3 s on / 2 s off |
| [`tests/motor_test.c`](tests/motor_test.c) | 8-phase driver test (each enable/PWM combination), LEDs + UART |
| [`tests/encoder_test.c`](tests/encoder_test.c) | encoder-only check: line levels, I2C reply, magnet status, live angle with % good reads; motor kept off |
| [`tests/rig_test.c`](tests/rig_test.c) | whole-rig check: sensors, live angles, ±30° motor test with PASS/FAIL hints |
| [`tests/furuta_daq_v2.5.c`](tests/furuta_daq_v2.5.c) | data logger used for the motor tests and rig bring-up |
| [`archive/furuta_balance_v3.0.c`](archive/furuta_balance_v3.0.c) | balance-only predecessor (hand-catch) |
| [`ccs_project/`](ccs_project/) | startup file + linker script for a CCS project |

The architecture is explained in [`docs/03_implementation.md`](../docs/03_implementation.md).

## Build (Code Composer Studio)

1. Install CCS (tested with 12.8) and **TivaWare C Series 2.2.0.295**.
2. New CCS project → device TM4C123GH6PM → "Empty project".
3. Replace `main.c` with `furuta_swingup_v3.1.c` (or any file from `tests/`; exactly one of them per build).
4. Project properties:
   - Include path: `<TivaWare>`
   - Predefined symbols: `PART_TM4C123GH6PM`, `ccs`
   - Linker: add `<TivaWare>/driverlib/ccs/Debug/driverlib.lib`
   - Use the startup file and `.cmd` from `ccs_project/` if your project doesn't already have them.
5. Build → Debug (flashes) → Resume.

Equivalent command-line compile check:

```
armcl -mv7M4 --code_state=16 --float_support=FPv4SPD16 -me -O2 \
      --include_path=<cgt>/include --include_path=<TivaWare> \
      --define=PART_TM4C123GH6PM --define=ccs -c furuta_swingup_v3.1.c
```

## Run

PuTTY → Serial, the LaunchPad's "Stellaris Virtual Serial Port", **115200 8N1**, flow control off. Turn on session logging to a `.csv`.

1. Arm centred, pendulum hanging still.
2. **L**: start logging.
3. **E**: swing-up → LQR. The LED goes red+blue while swinging, red while balancing.
4. **S** or space: stop.

First time on a new build: **Z** then **J** (arm sign, breakaway voltage), then **W** while tipping the pendulum by hand (pendulum sign, **2** flips it). Put the results in `ARM_SIGN_DEFAULT` / `PEND_SIGN_DEFAULT`.

## Tuning knobs (top of the file)

| Define | Default | Meaning |
|---|---|---|
| `K_TH, K_AL, K_THD, K_ALD` | from `matlab/lqr_gains.h` | LQR gains |
| `ARM_LIMIT_DEG` | 135 | brake + stop past this |
| `ENGAGE_FROM_DOWN_DEG` / `RELEASE_FROM_DOWN_DEG` | 165 / 150 | LQR catch / give-up window |
| `ENGAGE_MAX_ALD` | 6 rad/s | don't catch a fast pass |
| `SW_A0, SW_A_STEP, SW_A_CAP` | 40°, 8°, 100° | swing-up amplitude adaptation |
| `SW_KP, SW_KD` | 40, 0.4 | swing-up PD |
| `SW_FE, SW_EOFF` | 0.08, 0.03 | energy taper |
| `V_FF_POS / V_FF_NEG` | 3.0 / 2.1 V | friction feed-forward (key F) |
