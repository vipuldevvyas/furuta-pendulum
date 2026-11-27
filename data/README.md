# Data

Raw logs from the bench tests on the bare gearmotor (24–25 Nov 2026), captured with PuTTY from the DAQ firmware. Method and results: [`docs/02_motor_characterisation.md`](../docs/02_motor_characterisation.md).

| Folder / file | Test | Columns |
|---|---|---|
| `bench/torque_test.csv` | hanging mass on a 3 mm shaft, current at 12 V | mass_g, supply_V, current_A |
| `bench/test_a_loaded_speed/` | 100 % duty, 0–800 g load (files 1522–1533 are the 9 load steps) | trial, t_ms, raw, counts, omega_mrad_s, duty_pm |
| `bench/test_c_duty_sweep/` | no-load duty sweep 100 → 20 %, reverse check, coast-down (`…164614`) | same |
| `bench/test_d_breakaway/` | duty ramps until 8 counts of motion, 8 angles × 2 directions | same |

Lines starting with `#` are firmware comments and events (`# I2C LOST …`). Skip them when loading:

```matlab
T = readtable(file, 'CommentStyle', '#');
```

Angles are AS5600 counts (4096/rev). `omega_mrad_s` is a 20 ms windowed difference. `duty_pm` is duty in per-mille (1000 = 100 % = 12 V).
