# MATLAB: model, design, simulation

Tested on MATLAB R2020b with the Control System and Symbolic Math toolboxes. Run everything from this folder.

| File | Purpose |
|---|---|
| `furuta_params.m` | every physical parameter, with where it came from |
| `furuta_dynamics.m` | nonlinear equations of motion + motor + friction |
| `furuta_linear.m` | analytic A, B about upright |
| `derive_eom_check.m` | independent symbolic Lagrange derivation; checks `furuta_dynamics` to 1e-15 and the linearisation to 1e-12 |
| `design_lqr.m` | ZOH at 1 ms → `dlqr` with Bryson weights → `lqr_result.mat` + **`lqr_gains.h`** |
| `sim_balance.m` | balance sim with quantisation, friction, saturation, velocity window; robustness grid; catch range |
| `run_balance.m` | single balance run / plot helper |
| `sim_swing_adapt.m` | adaptive energy swing-up + LQR catch over an 18-case friction/inertia grid |
| `sim_results.txt` | saved output of all of the above |
| `figs/` | plots from the sims |
| `report/` | figure and slide-deck generator (`make_report_figs.m` → `make_deck.m`) |

## Typical loop

```matlab
p = furuta_params();      % edit values here after a new measurement
design_lqr                % new K -> lqr_gains.h
sim_balance               % does it still balance? robust?
sim_swing_adapt           % does the swing-up still reach the catch window?
```

Then copy the four `K_*` values from `lqr_gains.h` into the firmware.
