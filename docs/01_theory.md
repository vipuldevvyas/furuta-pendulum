# 1 · Theory and derivations

Everything here is implemented in [`matlab/furuta_dynamics.m`](../matlab/furuta_dynamics.m) and [`matlab/furuta_linear.m`](../matlab/furuta_linear.m). It is checked against an independent symbolic derivation in [`matlab/derive_eom_check.m`](../matlab/derive_eom_check.m), which agrees to 1×10⁻¹⁵ over 200 random states.

<p align="center"><img src="../matlab/report/figs/sketch_light.png" width="300" alt="Coordinates"></p>

## 1.1 Coordinates

| Symbol | Meaning |
|---|---|
| θ | arm angle about the vertical motor axis |
| α | pendulum angle, **α = 0 upright**, positive = tipped in the direction of positive arm motion |
| x = [θ, α, θ̇, α̇]ᵀ | state |
| u = V | motor voltage (the only input), saturates at ±12 V |

The firmware uses the same convention. With the pendulum hanging at power-up, the encoder zero is at "hanging", and the code maps it to α = ±π (±2048 counts).

## 1.2 Parameters

| Symbol | Value | Meaning |
|---|---|---|
| L_r | 0.0785 m | motor axis → pendulum pivot |
| J_r | J_arm + J_m = 5.25×10⁻⁵ + 0.81×10⁻⁴ kg·m² | arm (SolidWorks) + gearmotor at its output shaft |
| m_p | 0.027 kg | pendulum rod (6 mm) |
| L_p, l_p | 0.135 m, 0.0675 m | rod length, pivot → centre of mass |
| J_p | m_p(L_p²/12 + r²/4) + m_p l_p² = 1.64×10⁻⁴ kg·m² | pendulum about its pivot |
| J_ax | m_p r²/2 = 1.2×10⁻⁷ kg·m² | rod about its own axis |
| R, K_t, K_e | 17.5 Ω, 0.127 N·m/A, 0.281 V·s/rad | motor (see [motor characterisation](02_motor_characterisation.md)) |
| b_r, τ_c | 2.0×10⁻⁵ N·m·s/rad, 11.1 mN·m | arm viscous / Coulomb friction |
| b_p | 1×10⁻⁵ N·m·s/rad | pendulum pivot damping (placeholder until the free-swing test) |

## 1.3 Kinematics

Let r̂ = (cos θ, sin θ, 0) point along the arm, t̂ = (−sin θ, cos θ, 0) be tangent to the arm's circle, and ẑ point up. The pendulum swings in the t̂–ẑ plane, so its centre of mass is at

```math
\mathbf{p} = L_r\,\hat r + l_p \sin\alpha\,\hat t + l_p\cos\alpha\,\hat z .
```

Using $\dot{\hat r} = \dot\theta\,\hat t$ and $\dot{\hat t} = -\dot\theta\,\hat r$:

```math
\dot{\mathbf p} = (L_r\dot\theta + l_p\cos\alpha\,\dot\alpha)\,\hat t \;-\; l_p\sin\alpha\,\dot\theta\,\hat r \;-\; l_p\sin\alpha\,\dot\alpha\,\hat z
```

```math
|\dot{\mathbf p}|^2 = L_r^2\dot\theta^2 + 2L_r l_p\cos\alpha\,\dot\theta\dot\alpha + l_p^2\dot\alpha^2 + l_p^2\sin^2\!\alpha\,\dot\theta^2 .
```

The rod's angular velocity is $\boldsymbol\omega = \dot\theta\,\hat z + \dot\alpha\,\hat r$. Split along the rod axis and perpendicular to it, the rotational energy about the centre of mass is

```math
T_{rot} = \tfrac12 J_{ax}\cos^2\!\alpha\,\dot\theta^2 + \tfrac12 J_{cm}\sin^2\!\alpha\,\dot\theta^2 + \tfrac12 J_{cm}\dot\alpha^2 .
```

## 1.4 Lagrangian

With $J_p = J_{cm} + m_p l_p^2$:

```math
T = \tfrac12\big(J_r + m_pL_r^2 + J_p\sin^2\!\alpha + J_{ax}\cos^2\!\alpha\big)\dot\theta^2 + m_pL_rl_p\cos\alpha\,\dot\theta\dot\alpha + \tfrac12 J_p\dot\alpha^2
```

```math
V = m_p g\, l_p\cos\alpha, \qquad \mathcal L = T - V .
```

This gives the mass matrix

```math
M(\alpha) = \begin{bmatrix} J_r + m_pL_r^2 + J_p\sin^2\alpha + J_{ax}\cos^2\alpha & m_pL_rl_p\cos\alpha \\ m_pL_rl_p\cos\alpha & J_p\end{bmatrix}.
```

## 1.5 Equations of motion

Apply Euler–Lagrange, $\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot q} - \frac{\partial\mathcal L}{\partial q} = Q$, with $\Delta J = J_p - J_{ax}$:

```math
M_{11}\ddot\theta + M_{12}\ddot\alpha = \tau_m - \tau_f - 2\Delta J\sin\alpha\cos\alpha\,\dot\theta\dot\alpha + m_pL_rl_p\sin\alpha\,\dot\alpha^2
```

```math
M_{12}\ddot\theta + J_p\ddot\alpha = \Delta J\sin\alpha\cos\alpha\,\dot\theta^2 + m_pgl_p\sin\alpha - b_p\dot\alpha
```

Motor and friction, all at the output shaft (the gearbox is inside the motor and treated as part of it, so N = 1):

```math
\tau_m = \frac{K_t}{R}\,(V - K_e\dot\theta), \qquad \tau_f = b_r\dot\theta + \tau_c\,\mathrm{sgn}(\dot\theta).
```

The motor's inductance is neglected: its electrical time constant is microseconds against a 1 ms loop. In simulation the Coulomb term is smoothed as $\tau_c\tanh(\dot\theta/0.01)$.

## 1.6 Linearisation about upright

At α = 0 (sin α ≈ α, cos α ≈ 1, products of rates ≈ 0), define

```math
a = J_r + m_pL_r^2 + J_{ax},\quad c = m_pL_rl_p,\quad D = aJ_p - c^2,\quad B_{eq} = \frac{K_tK_e}{R} + b_r,\quad k_g = m_pgl_p .
```

```math
\dot x = Ax + Bu,\qquad
A = \begin{bmatrix}0&0&1&0\\0&0&0&1\\0&-\frac{c\,k_g}{D}&-\frac{J_pB_{eq}}{D}&\frac{c\,b_p}{D}\\0&\frac{a\,k_g}{D}&\frac{c\,B_{eq}}{D}&-\frac{a\,b_p}{D}\end{bmatrix},\qquad
B = \frac{K_t}{R\,D}\begin{bmatrix}0\\0\\J_p\\-c\end{bmatrix}.
```

With the measured parameters:

- Open-loop poles: **0, +12.14, −5.80, −18.2 rad/s**. The +12.14 pole is the falling pendulum, with a time constant of 82 ms.
- The controllability matrix has rank 4, so the motor voltage alone can control every state.
- Back-EMF damping $K_tK_e/R = 2.0\times10^{-3}$ N·m·s/rad is about 100× the viscous friction. The motor's own electrical damping dominates the arm.
- Predicted small-swing period with the arm held: $T = 2\pi\sqrt{J_p/(m_pgl_p)} = 0.602$ s. This is a check to run on the rig.

## 1.7 Discrete LQR

The firmware runs at T_s = 1 ms, so the design is done on the zero-order-hold discretisation:

```math
x_{k+1} = \Phi x_k + \Gamma u_k,\qquad \Phi = e^{AT_s},\quad \Gamma = \int_0^{T_s} e^{A\tau}d\tau\,B .
```

Minimise $J = \sum_k \big(x_k^TQx_k + R\,u_k^2\big)$. The optimal law is $u_k = -Kx_k$ with

```math
K = (R + \Gamma^TP\Gamma)^{-1}\Gamma^TP\Phi,
```

where P solves the discrete algebraic Riccati equation $P = \Phi^TP\Phi - \Phi^TP\Gamma(R+\Gamma^TP\Gamma)^{-1}\Gamma^TP\Phi + Q$.

**Weights from Bryson's rule** ($Q_{ii} = 1/x_{i,\max}^2$, $R = 1/u_{\max}^2$):

| | Largest accepted | Weight |
|---|---|---|
| θ | 0.5 rad | 4 |
| α | 0.05 rad (≈ 3°) | 400 |
| θ̇ | 10 rad/s | 0.01 |
| α̇ | 5 rad/s | 0.04 |
| V | 8 V | R = 0.0156 |

**Result** ([`design_lqr.m`](../matlab/design_lqr.m) → [`lqr_gains.h`](../matlab/lqr_gains.h)):

```math
K = [\,-15.05,\ -193.56,\ -7.07,\ -11.36\,] \quad\text{(V/rad, V/(rad/s))}
```

The closed-loop poles are −2.64 ± 2.32j (slow arm pair) and −64.5 ± 41.0j (fast pendulum pair). One degree of pendulum tilt asks for 3.4 V, so the controller is deliberately stiff.

## 1.8 State estimation

The AS5600 gives 4096 counts/rev (0.088°). Velocities come from a windowed difference:

```math
\hat{\dot\theta}_k = \frac{\theta_k - \theta_{k-W}}{W\,T_s},\qquad W = 20 .
```

This adds about W·T_s/2 = 10 ms of lag, which is small against the 82 ms instability. One count of noise becomes $q/(WT_s) = 0.077$ rad/s, so the α̇ gain turns it into a **0.87 V** step. With W = 5 it would be 3.5 V of chatter. Simulation shows both windows balance, so the firmware keeps W = 20.

## 1.9 Energy-based swing-up

Take the pendulum energy, zero at upright:

```math
E = \tfrac12 J_p\dot\alpha^2 + m_pgl_p(\cos\alpha - 1),\qquad E_{\text{hanging}} = -2m_pgl_p,\quad E_{\text{upright}} = 0 .
```

From the second equation of motion (ignoring the small θ̇² term), its rate of change is

```math
\dot E = J_p\dot\alpha\ddot\alpha - m_pgl_p\sin\alpha\,\dot\alpha = -\,m_pL_rl_p\cos\alpha\;\dot\alpha\,\ddot\theta \;-\; b_p\dot\alpha^2 .
```

So **arm acceleration pumps energy** whenever it opposes $\dot\alpha\cos\alpha$. This is the idea behind Åström & Furuta's energy controller, $\ddot\theta \propto (E_{ref} - E)\,\mathrm{sgn}(\dot\alpha\cos\alpha)$.

Our motor is voltage-driven with a lot of friction, so it can't track an acceleration command directly. The firmware instead commands a **position target** and lets a PD loop produce the acceleration:

```math
s = \mathrm{sgn}(\dot\alpha\cos\alpha),\qquad
f = \mathrm{clamp}\!\left(\frac{E_{\text{off}}\cdot 2m_pgl_p - E}{F_E\cdot 2m_pgl_p},\,-1,\,1\right)
```

```math
\theta_{ref} = -s\,A\,f,\qquad V = K_P(\theta_{ref} - \theta) - K_D\dot\theta,\quad |V|\le 12 .
```

- **f** throttles pumping as E approaches the upright energy, so the pendulum arrives slowly instead of flying over. It reverses sign (brakes) if there is too much energy.
- **Adaptive amplitude A.** Friction on the real arm was uncertain by about 3×, so no fixed A works everywhere (the fixed-amplitude sweep in `sim_results.txt` found no setting that works at both friction levels). A starts at 40°. At every turning point of α̇, if the swing peak didn't climb at least 2°, A grows by 8°, up to a cap of 100°.
- Settings: K_P = 40 V/rad, K_D = 0.4 V·s/rad, F_E = 0.08, E_off = 0.03.

## 1.10 Hand-over and safety logic

| Condition | Action |
|---|---|
| \|α\| ≤ 15° (≥ 165° from hanging) **and** \|α̇\| ≤ 6 rad/s **and** \|θ\| < 120° | LQR engages, with θ_ref = θ for a bumpless start |
| LQR running | θ_ref ramps to 0 at 0.3 rad/s, so the arm drifts back to centre |
| \|α\| > 30° (< 150° from hanging) | LQR releases → re-swing (started with E) or wait (hand-catch mode) |
| \|θ\| ≥ 135° | motor brake, controller off |
| sensor lost | motor off |
| swing-up > 30 s | give up, motor off |

The 15° / 30° gap is hysteresis, so the controller doesn't flap at the boundary. The ±135° arm limit protects the pendulum-encoder wires that cross the rotating joint.

## 1.11 Friction compensation (optional, key F)

Coulomb friction makes the arm stick and slip around the setpoint, which shows up as a slow ±5° wobble in simulation. The fix is a feed-forward in the direction of the command, blended in linearly over ±1 V so it can't chatter at u = 0:

```math
u \leftarrow u + \mathrm{clamp}(u/1\,\text{V},-1,1)\cdot V_{ff}^{\pm}
```

From the motor model, $V_{ff} = \tau_cR/K_t = 1.53$ V; in simulation this cuts arm wobble from ±5.6° to ±0.8°. On the assembled arm the jog test found breakaway at about +4.6 V / −3.5 V, so the firmware uses +3.0 V / −2.1 V. Friction is clearly direction-dependent once the arm and pendulum wiring are on.
