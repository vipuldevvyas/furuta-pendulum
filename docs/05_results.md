# 5 · Results

Every number on this page is tagged **[SIM]** (from the MATLAB model) or **[RIG]** (measured on the hardware). The complete simulation output is in [`matlab/sim_results.txt`](../matlab/sim_results.txt).

## 5.1 Open-loop plant [SIM]

<img src="../matlab/report/figs/poles.png" width="560" alt="Pole map">

| | |
|---|---|
| Open-loop poles | 0, **+12.14**, −5.80, −18.2 rad/s |
| Time to fall (1/pole) | 82 ms (the 1 ms loop is 80× faster) |
| Controllability | rank 4 of 4 |
| Free-swing period (arm held) | 0.602 s, to be checked on the rig |
| Stall torque vs Coulomb friction | 81 vs 11 mN·m |

## 5.2 LQR balance [SIM]

The realistic model includes Coulomb friction, ±12 V saturation, 4096-count quantisation, the 20 ms velocity window and the 1 ms zero-order hold.

<img src="../matlab/report/figs/balance.png" width="720" alt="Balance from 5 degrees">

| Case (5° start) | Pendulum RMS | Arm peak-to-peak | Peak V |
|---|---|---|---|
| ideal (exact state, no friction) | 0.00° | 0° | 12.0 |
| **realistic, W = 20 ms (firmware)** | **0.24°** | 11° | 12.0 |
| realistic, W = 5 ms | 0.24° | 9° | 12.0 |
| realistic + friction feed-forward | 0.11° | 1.6–4° | 12.0 |

After the first 0.1 s the voltage stays under ±4 V; the full 12 V is only used for the catch itself.

### Robustness [SIM]

The same gains were run against a plant with different parameters (5° start, 20 ms window). Cells show pendulum RMS · arm peak-to-peak:

| J_m (kg·m²) | τ_c = 11 mN·m | τ_c = 20 mN·m |
|---|---|---|
| 0.60×10⁻⁴ | 0.23° · 11° | 0.49° · 21° |
| 0.81×10⁻⁴ (design) | 0.24° · 11° | 0.49° · 22° |
| 1.80×10⁻⁴ | 0.25° · 11° | 0.50° · 22° |

**All 24 grid cases balance**, including W = 5 ms and pendulum damping 10× the guess.

### Catch range [SIM]

<img src="../matlab/report/figs/catch.png" width="560" alt="Catch range">

The largest release angle the controller still recovers from is **31°** (32° with a 5 ms window). The firmware only engages inside 15°, which leaves a 2× margin.

### Velocity window [SIM]

<img src="../matlab/report/figs/chatter.png" width="560" alt="Velocity window chatter">

A 20 ms window turns one encoder count into 0.87 V on the motor; a 5 ms window, 3.5 V. Both balance, so the firmware keeps the quieter 20 ms.

## 5.3 Swing-up [SIM]

<img src="../matlab/figs/swingup.png" width="720" alt="Swing-up">

Adaptive energy swing-up (A₀ 40°, +8° per half-swing, cap 100°, K_P 40, K_D 0.4, F_E 0.08) handing over to LQR at 165°:

| τ_c (mN·m) \ J_m | 0.6×10⁻⁴ | 0.81×10⁻⁴ | 1.8×10⁻⁴ |
|---|---|---|---|
| 8 | ✅ 0.6 s, \|θ\| 62° | ✅ 0.6 s, 65° | ✅ 1.2 s, 82° |
| 11 (bench) | ✅ 0.6 s, 61° | ✅ 0.6 s, 63° | ✅ 1.1 s, 77° |
| 18 | ✅ 6.7 s, 117° | ✅ 0.8 s, 69° | ✅ 1.3 s, 76° |
| 25 | ✅ 4.9 s, 100° | ✅ 4.7 s, 110° | ✅ 9.4 s, 103° |
| 30 | ✅ 3.4 s, 58° | ✅ 4.4 s, 82° | ✅ 5.8 s, 114° |
| 35 | ✅ 3.1 s, 67° | ✅ 6.2 s, 88° | ❌ no catch in 25 s |

**17 of 18 cases** swing up, catch and hold for 5 s. The arm never goes past **117°** (limit 135°). By comparison, the best *fixed*-amplitude law worked at only one friction level (see the bottom of `sim_results.txt`).

## 5.4 Rig bring-up [RIG]

| Check | Result |
|---|---|
| Arm encoder (I2C0) | ✅ reads at 1 kHz; MD = 1, AGC 121–128 (magnet on the weak side) |
| Pendulum encoder (I2C1) | ✅ reads at 1 kHz when the wiring is solid; ⚠️ intermittent while the arm moves (wiring being fixed) |
| I2C robustness | occasional `LOST`/`BACK` pairs on the arm bus, recovered in 2 ms |
| Arm sign | +1 (J test: +V moves the raw count positive) |
| Pendulum sign | −1 (W test) |
| Assembled-arm breakaway | +4.6 to +6.5 V, −3.5 V (bare motor: 1.7 V both ways) |
| Firmware v3.1 | builds clean, flashed, boots with K = [−15.05 −193.56 −7.07 −11.36] |

## 5.5 On the real robot: pending 🔧

The table below will be filled from logged runs (`L` → CSV) as they happen. **None of these have been measured yet.**

| Metric | Simulation says | Rig |
|---|---|---|
| Free-swing period (arm held) | 0.602 s | _pending_ |
| Pendulum damping b_p | 1×10⁻⁵ (guess) | _pending_ |
| Hand-catch → balance (B) | catches within 31° | _pending_ |
| Balance: pendulum RMS | 0.24° (0.11° with FF) | _pending_ |
| Balance: arm wobble | ±5.6° (±0.8° with FF) | _pending_ |
| Swing-up time (E) | 0.6–9 s | _pending_ |
| Swing-up arm max | ≤ 117° | _pending_ |

Planned order: fix the pendulum wiring → free-swing test → **B** hand-catch → **E** full swing-up → video.

> 📹 _Video of the first balance goes here._
