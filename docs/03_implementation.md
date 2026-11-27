# 3 · Implementation

The controller is one C file, [`firmware/furuta_swingup_v3.1.c`](../firmware/furuta_swingup_v3.1.c) (~1000 lines, TivaWare driverlib, no RTOS). This page is the guided tour.

## 3.1 Timing: a deterministic 1 kHz super-loop

```
main()
 ├─ HW_Init()          80 MHz PLL, FPU on, UART0, PWM0 20 kHz, I2C0 + I2C1 @ 100 kHz, Timer0 1 kHz
 ├─ EncStartup(arm), EncStartup(pend)
 └─ while (1)
      ServiceTick()     wait for Timer0 flag → read both encoders in parallel → state x
      Control()         IDLE / SWING / ARMED / BALANCE → motor volts
      HandleCommand()   any keys from the UART
      LogRow()          every 10th tick when logging (100 Hz CSV)
      TxPump()          drain the UART TX queue without blocking
```

- **No interrupts in the control path.** The loop spins on the Timer0 timeout flag, so every iteration starts exactly 1 ms after the previous one. If an iteration runs long, the flag is already set at the end, and an **overrun counter** records it (shown by **P**).
- **The UART never blocks the loop.** Text goes into a ring buffer, and `TxPump()` moves bytes into the hardware FIFO only while there is room. A burst of log text can't delay a control update.
- **FPU on.** All control math is single-precision float (`FPUEnable()` + lazy stacking). On the M4F that takes microseconds.

## 3.2 Sensors: two AS5600s on two I2C buses

Both AS5600s have the same fixed address (0x36), so a shared bus would need a multiplexer. Instead, the arm uses **I2C0 (PB2/PB3)** and the pendulum **I2C1 (PA6/PA7)**. `ReadAllAngles()` interleaves the two transactions step by step: both START+register writes, then both receive-starts, then both finishes. Both angles arrive in roughly the time of one read.

Reliability features, each added after a real failure (see [problems and fixes](04_problems_and_fixes.md)):

| Feature | What it does |
|---|---|
| 100 kHz bus | more margin on long jumper wires near a PWM motor |
| Timeouts on every wait | a stuck bus can never hang the 1 ms loop |
| **Bus recovery** | after a failure: clock SCL up to 9 times until the slave releases SDA, then send STOP and re-init the peripheral |
| LOST / BACK events | `# I2C LOST arm t=…` / `# I2C BACK (re-synced)` lines in the log, so dropouts are visible in the data |
| Re-sync on recovery | the unwrapped count re-anchors, so a dropout can't fake a huge jump |
| Probe of absent sensors | a missing encoder is retried every 0.5 s; plug it in and it comes back |
| `EncHealthy()` | 2 or more consecutive failures → controller stops the motor |

**Angle processing** (`EncUpdate`): each 12-bit raw reading is unwrapped (steps over ±2048 counts are wrapped) into a continuous count. That count goes into a 32-entry ring buffer for the velocity window.

```
th  = armSign  * arm.unwrapped                    * 2π/4096        (0 at Z)
al  = wrap(pendSign * pend.unwrapped - 2048)      * 2π/4096        (0 = upright)
thd = armSign  * (count_now - count_20ms_ago)     * 2π/4096 / 0.02
ald = pendSign * (count_now - count_20ms_ago)     * 2π/4096 / 0.02
```

## 3.3 Motor drive

The BTS7960 is two half-bridges. RPWM (PB6) and LPWM (PB7) are 20 kHz PWM outputs from PWM module 0. R_EN and L_EN (PE3, PE4) enable the bridge.

| `MotorVolts(v)` | RPWM | LPWM |
|---|---|---|
| v > 0 | duty = v/12 | 0 |
| v < 0 | 0 | duty = \|v\|/12 |

`MotorBrake()` turns both low sides on, shorting the motor so back-EMF stops it fast. `MotorOff()` drops the enables so the motor coasts. The output is clamped to ±12 V.

## 3.4 Modes

```
             E (pendulum still)                 |al|≤15°, |ald|≤6, |th|<120°
   IDLE ──────────────────────────▶ SWING ───────────────────────────────▶ BALANCE
    ▲  ▲                              ▲  │                                     │
    │  │ S / limit / sensor lost      │  └── 30 s timeout ──▶ IDLE             │ |al|>30°
    │  └──────────────────────────────┴────────────────────────────────────────┤
    │                                  (started with E: re-swing)              │
    │          B                       |al|≤15°…                               │
    └──────────────────▶ ARMED ───────────────────────▶ BALANCE ◀─────────────┘
                   (hand-catch: you lift it)            (started with B: back to ARMED)
```

| Mode | LED | Output |
|---|---|---|
| IDLE | blue | motor off |
| ARMED (hand-catch) | green | motor off, waiting for the catch window |
| SWING | red + blue | energy swing-up |
| BALANCE | red | LQR |

## 3.5 Control code

**Swing-up**, every 1 ms ([theory](01_theory.md#19-energy-based-swing-up)):

```c
E = 0.5f*P_JP*ald*ald + P_MGL*(cosf(al) - 1.0f);           // 0 upright, -2mgl hanging
// at each turning point of ald: if the last half-swing didn't climb 2 deg, A += 8 deg (cap 100)
s = (ald*cosf(al) >= 0) ? 1 : -1;
f = clamp((SW_EOFF*2mgl - E) / (SW_FE*2mgl), -1, 1);         // taper near upright energy
u = SW_KP*(-s*swA*f - th) - SW_KD*thd;                       // PD to a moving target
```

**Balance**:

```c
thRef -> 0 at 0.3 rad/s                                       // bumpless: starts at th at catch
u = -(K_TH*(th - thRef) + K_AL*al + K_THD*thd + K_ALD*ald);
if (ffOn) u += clamp(u/1V, -1, 1) * (u > 0 ? 3.0 : 2.1);      // friction feed-forward
```

**Safety**, checked before any control output every tick:

1. Either encoder unhealthy → motor off, IDLE.
2. |θ| > 135° while swinging or balancing → **brake**, IDLE.
3. Swing-up running > 30 s → motor off, IDLE.
4. **S** or space at any time → motor off, IDLE.

## 3.6 Start-up procedure inside `E`

1. Refuse unless both encoders are healthy and the pendulum and arm are still (|α̇|, |θ̇| < 0.3 rad/s).
2. Auto-zero: arm here = 0, pendulum hanging = ±180°.
3. Clear the velocity history, set `autoSwing`, enter SWING.

## 3.7 Logging

With **L** on, one CSV row goes out every 10 ms:

```
t_ms,mode,th_mrad,al_mrad,thd_mrad_s,ald_mrad_s,u_mV,duty_pm
```

Integers only (milli-units), so no float formatting is needed on the MCU. Lines starting with `#` are events and comments; strip them before loading. PuTTY's session log writes it straight to disk.

## 3.8 Firmware history

| Version | What changed |
|---|---|
| v2.1–2.2 | motor test DAQ, analog AS5600 OUT |
| v2.3 | analog OUT found dead → RAW ANGLE over I2C0 |
| v2.4 | 100 kHz, bus recovery, LOST/BACK markers |
| v2.5 | second AS5600 on I2C1, parallel reads, arm soft limit, brake key ([`tests/furuta_daq_v2.5.c`](../firmware/tests/furuta_daq_v2.5.c)) |
| v3.0 | LQR balance with hand-catch, J/W sign tests ([`archive/`](../firmware/archive/)) |
| **v3.1** | adaptive energy swing-up, E/L/S workflow, friction feed-forward, ramped jog |
