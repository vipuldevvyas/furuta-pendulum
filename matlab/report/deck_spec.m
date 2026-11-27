function S = deck_spec(N, figdir)
%DECK_SPEC  Content and layout of every slide (16:9, 13.333 x 7.5 in).
%   Each slide: .dark (logical), .el (cell array of element structs).
%   Elements are drawn by build_deck.m (pptx) and preview_deck.m (png).

C = deck_colors(); h = C.hex;
F = @(name) fullfile(figdir, [name '.png']);
S = {};
[~, io] = sort(abs(real(N.cl)));
clS = N.cl(io(1)); clF = N.cl(io(end));     % slow (arm) and fast (pendulum) pairs
plS = sprintf('%.1f ± %.1fj', real(clS), abs(imag(clS)));
R_ohm = 17.5;
gapA = (12.1 - R_ohm*(N.I0 + (0:100:800)/1000*9.81*0.003/N.Kt))/N.Ke - N.testA_w;   % model - Test A
gapTxt = sprintf('%.0f–%.0f', min(gapA), max(gapA));
plF = sprintf('%.0f ± %.0fj', real(clF), abs(imag(clF)));

% Shared geometry
LX = 0.6;  CW = 12.133;                  % left margin, content width
CH = [LX 1.8 7.9 4.9];                   % big chart slot
RX = 8.85; RW = 3.883;                   % right column
HW = 5.9;  HX2 = 6.833;                  % half-width charts
cardStack = @(items) stack_cards(RX, 1.8, RW, 1.47, 0.25, items, h);

% ------------------------------------------------------------------ 1
s = slide(true);
s.el{end+1} = P(8.2, 1.45, 4.6, 4.6, F('sketch_dark'));
s.el{end+1} = T(0.8, 1.75, 7.2, 0.4, 'TM4C123  ·  BTS7960  ·  2 × AS5600  ·  12 V gearmotor', 'size', 14, 'color', h.ondark);
s.el{end+1} = T(0.8, 2.2, 7.4, 1.15, 'Furuta Pendulum', 'size', 54, 'bold', true, 'font', 'Cambria', 'color', h.white);
s.el{end+1} = T(0.8, 3.4, 7.0, 1.0, 'Motor characterisation, modelling and LQR balance design', 'size', 22, 'color', h.ondark);
s.el{end+1} = T(0.8, 4.65, 7.0, 0.4, 'Progress report  ·  26 November 2026', 'size', 14, 'color', h.copper, 'bold', true);
S{end+1} = s;

% ------------------------------------------------------------------ 2
s = slide(false, 'Where the project stands', ...
    'Motor, model and controller are done on the bench and in simulation; the assembled rig is being brought up');
cw = (CW - 3*0.3)/4;
stages = {
 '01', 'Hardware & logging', 'TM4C123 firmware v2.5 reads both encoders every 1 ms and drives the motor through a BTS7960.', 'In progress', h.cutint
 '02', 'Motor tests', 'Torque test, no-load duty sweep, breakaway ramps and coast-down on the bare gearmotor.', 'Done', h.tltint
 '03', 'Mechanical model', 'Masses, lengths and inertias measured; equations of motion derived and checked symbolically.', 'Done', h.tltint
 '04', 'Simulation & LQR', 'Discrete LQR at 1 ms, tested on the nonlinear model with friction, quantisation and sensor lag.', 'Done in simulation', h.tltint};
for k = 1:4
    x = LX + (k-1)*(cw + 0.3);
    s.el{end+1} = R(x, 1.9, cw, 4.25, h.card);
    s.el{end+1} = T(x+0.2, 2.05, cw-0.4, 0.6, stages{k,1}, 'size', 28, 'bold', true, 'color', h.copper, 'font', 'Cambria');
    s.el{end+1} = T(x+0.2, 2.75, cw-0.4, 0.5, stages{k,2}, 'size', 18, 'bold', true, 'color', h.slate);
    s.el{end+1} = T(x+0.2, 3.3, cw-0.4, 1.9, stages{k,3}, 'size', 14, 'color', h.slate);
    s.el{end+1} = T(x+0.2, 5.4, cw-0.4, 0.45, stages{k,4}, 'size', 13, 'bold', true, 'color', h.slate, 'fill', stages{k,5}, 'valign', 'middle', 'align', 'center');
end
s.el{end+1} = T(LX, 6.35, CW, 0.45, 'Next: get both encoders reading, check the signs, then run the free-swing and step tests on the assembled rig.', 'size', 15, 'color', h.slate);
S{end+1} = s;

% ------------------------------------------------------------------ 3
s = slide(false, 'Rig hardware and data logging', ...
    'The gearbox is built into the motor, so every measurement is the whole unit seen at its output shaft');
boxes = { % x, w, title, body
 0.6,  2.2,  'PC',               'PuTTY, COM39, 115200 baud'
 3.3,  2.6,  'TM4C123 LaunchPad', '1 kHz timer loop, PWM, both encoders'
 6.4,  2.4,  'BTS7960 driver',     'H-bridge, 20 kHz PWM, brake or coast'
 9.3,  3.433,'12 V gearmotor',     'Built-in gearbox; arm bolted to the output shaft'};
for k = 1:4
    s.el{end+1} = R(boxes{k,1}, 1.95, boxes{k,2}, 1.35, h.card);
    s.el{end+1} = T(boxes{k,1}+0.15, 2.05, boxes{k,2}-0.3, 0.4, boxes{k,3}, 'size', 16, 'bold', true, 'color', h.slate);
    s.el{end+1} = T(boxes{k,1}+0.15, 2.45, boxes{k,2}-0.3, 0.8, boxes{k,4}, 'size', 13, 'color', h.muted);
end
for xa = [2.8 5.9 8.8]
    s.el{end+1} = T(xa, 2.3, 0.5, 0.6, '→', 'size', 26, 'color', h.copper, 'align', 'center', 'valign', 'middle');
end
sens = {2.0, 'AS5600 — arm angle', 'I2C0: SCL PB2, SDA PB3 · 4096 counts/rev'
        5.6, 'AS5600 — pendulum angle', 'I2C1: SCL PA6, SDA PA7 · 4096 counts/rev'};
for k = 1:2
    s.el{end+1} = R(sens{k,1}, 3.85, 3.3, 1.2, h.tltint);
    s.el{end+1} = T(sens{k,1}+0.15, 3.93, 3.0, 0.4, sens{k,2}, 'size', 15, 'bold', true, 'color', h.teal);
    s.el{end+1} = T(sens{k,1}+0.15, 4.33, 3.0, 0.65, sens{k,3}, 'size', 13, 'color', h.slate);
end
s.el{end+1} = T(3.85, 3.3, 3.6, 0.55, '↑  read every 1 ms over I2C', 'size', 13, 'color', h.muted, 'align', 'center', 'valign', 'middle');
stats = {'1 kHz', 'control and sample rate'; '0.088°', 'one encoder count'; '20 ms', 'velocity window in firmware'; '100 Hz', 'rows written to the CSV log'};
sw = (CW - 3*0.3)/4;
for k = 1:4
    x = LX + (k-1)*(sw + 0.3);
    s.el = [s.el, stat(x, 5.4, sw, 1.3, stats{k,1}, stats{k,2}, h.white, h)];
end
S{end+1} = s;

% ------------------------------------------------------------------ 4
s = slide(false, 'Bench tests on the bare gearmotor', ...
    'All at the output shaft, about 12 V supply, after a 2–5 minute warm-up');
rows = {
 'Test', 'Method', 'Gives', 'Status'
 'Torque test', 'Hanging mass 0–1117 g (max load) on the 3 mm shaft at 12.1 V; read current', 'Kt, I₀, stall torque', 'Done'
 'Test A — loaded speed', '100 % duty, masses 0–800 g, log speed (no meter readings)', 'Speed against load', 'Done: below the model'
 'Test C — duty sweep', 'No load, duty 100 % → 20 %; read current, log speed', 'Ke, ω₀, b, τc, deadzone', 'Done'
 'Reverse check', 'Test C at 100 % in reverse', 'Symmetry', sprintf('Done: %.1f %% apart', 100*N.rev_diff)
 'Test D — breakaway', 'Duty ramp +0.1 % per 50 ms, 8 start angles × 2 directions', 'Static friction', 'Done, 16 ramps'
 'Coast-down', 'Cut power at full speed, log speed until stop', 'Gearmotor inertia Jm', 'Rough, 1 usable trial'
 'Spin-up fit', 'First-order fit to the angle when 100 % is switched on', 'Gearmotor inertia Jm', sprintf('Done, %d clean runs', N.n_spin)
 'Test B — gear ratio', 'Not needed', '—', 'Skipped: one unit (N = 1)'};
s.el{end+1} = TB(LX, 1.85, [2.6 4.6 2.6 2.333], 0.5, rows, h);
S{end+1} = s;

% ------------------------------------------------------------------ 5
s = slide(false, 'One motor model, measured at the output shaft', ...
    'Gearbox and motor are one black box (N = 1); all six numbers below come from the bench tests');
s.el{end+1} = T(LX, 1.85, CW, 1.15, 'J · dω/dt  =  (Kt / R)·(V − Ke·ω)  −  b·ω  −  τc·sgn(ω)', ...
    'size', 28, 'font', 'Cambria', 'color', h.slate, 'fill', h.card, 'align', 'center', 'valign', 'middle');
terms = {'17.5 Ω', 'R', 'winding resistance', 'multimeter'
         sprintf('%.3f N·m/A', N.Kt), 'Kt', 'torque constant', 'torque test'
         sprintf('%.3f V·s/rad', N.Ke), 'Ke', 'back-EMF constant', 'Test C'
         sprintf('%.0f mN·m', 1e3*N.tau_c), 'τc', 'Coulomb friction', 'Test C'
         '≈ 2×10⁻⁵', 'b', 'viscous, N·m·s/rad', 'Test C'
         sprintf('%.2f×10⁻⁴', 1e4*N.J_spin), 'Jm', 'inertia, kg·m²', 'spin-up fit'};
tw = (CW - 5*0.25)/6;
for k = 1:6
    x = LX + (k-1)*(tw + 0.25);
    s.el{end+1} = R(x, 3.3, tw, 2.25, h.white);
    s.el{end+1} = T(x+0.1, 3.4, tw-0.2, 0.5, terms{k,2}, 'size', 22, 'bold', true, 'font', 'Cambria', 'color', h.teal);
    s.el{end+1} = T(x+0.1, 3.95, tw-0.2, 0.5, terms{k,1}, 'size', 18, 'bold', true, 'color', h.copper);
    s.el{end+1} = T(x+0.1, 4.5, tw-0.2, 0.45, terms{k,3}, 'size', 13, 'color', h.slate);
    s.el{end+1} = T(x+0.1, 4.95, tw-0.2, 0.45, ['from ' terms{k,4}], 'size', 12, 'color', h.muted);
end
s.el{end+1} = T(LX, 5.85, CW, 0.8, sprintf(['Back-EMF damping Kt·Ke/R = %.1f×10⁻³ N·m·s/rad is about 100 times the viscous term, ' ...
    'so the motor''s own electrical damping dominates.'], 1e3*N.emf_damp), 'size', 15, 'color', h.slate);
S{end+1} = s;

% ------------------------------------------------------------------ 6
s = slide(false, sprintf('Torque test: Kt = %.3f N·m/A', N.Kt), ...
    'Hanging mass on the 3 mm output shaft at 12.1 V; torque τ = m·g·r against the measured current');
s.el{end+1} = P(CH(1), CH(2), CH(3), CH(4), F('torque_test'));
s.el = [s.el, cardStack({sprintf('%.3f N·m/A', N.Kt), sprintf('torque constant, slope over all 19 points, 0–1117 g (R² %.2f)', N.Kt_R2)
                         sprintf('%.3f A', N.I0),     sprintf('no-load current I₀ → friction ≈ %.1f mN·m', 1e3*N.tau_fric)
                         sprintf('≈ %.0f mN·m', 1e3*N.tau_stall), sprintf('max torque: line at stall current V/R = %.1f/%.1f = %.2f A', N.V_tt, N.R_meas, N.I_stall)})];
S{end+1} = s;

% ------------------------------------------------------------------ 7
s = slide(false, 'Test C: no-load duty sweep', ...
    sprintf('%.0f minutes of logging, 100 %% down to 20 %% duty, speed from the AS5600 over I2C', N.testC_raw_minutes));
s.el{end+1} = P(CH(1), CH(2), CH(3), CH(4), F('testC_raw'));
s.el{end+1} = R(RX, 1.8, RW, 4.9, h.card);
s.el{end+1} = T(RX+0.2, 1.95, RW-0.4, 0.45, 'What the raw log showed', 'size', 17, 'bold', true, 'color', h.slate);
notes7 = {'Friction falls as the gearbox warms: current dropped 130 → 100 mA in 30–40 s at 20 % duty. Warm up 2–5 min first.'
          'Magnet runout gives about ±30 % speed ripple per revolution, so steady speeds come from the slope of angle against time.'
          'The 90 % runs lost sensor readings to I2C dropouts, so that point is left out of every fit.'};
for k = 1:3
    s.el{end+1} = T(RX+0.2, 2.5 + (k-1)*1.37, RW-0.4, 1.3, notes7{k}, 'size', 14, 'color', h.slate);
end
S{end+1} = s;

% ------------------------------------------------------------------ 8
s = slide(false, sprintf('Back-EMF constant Ke = %.3f V·s/rad', N.Ke), ...
    'Steady speed is linear in duty, and back-EMF (duty × supply − I·R) is linear in speed');
s.el{end+1} = P(LX, 1.75, HW, 4.0, F('testC_speed_duty'));
s.el{end+1} = P(HX2, 1.75, HW, 4.0, F('testC_backemf'));
st = {sprintf('%.3f V·s/rad', N.Ke), sprintf('Ke, back-EMF constant (R² %.3f)', N.Ke_R2)
      sprintf('%.1f rad/s', N.w0),   'no-load speed ω₀ at 12 V'
      sprintf('≈ %.2f', N.eta),      'gearbox efficiency η = Kt / Ke'
      sprintf('%.1f %%', N.deadzone_kin), 'duty where it stops turning'};
s.el = [s.el, stat_row(LX, 5.9, CW, 0.95, st, h)];
S{end+1} = s;

% ------------------------------------------------------------------ 9
s = slide(false, 'Friction is almost all Coulomb', ...
    'Friction torque Kt·I against steady speed for the no-load runs');
s.el{end+1} = P(CH(1), CH(2), CH(3)*4.55/4.9, 4.55, F('testC_friction'));
s.el = [s.el, cardStack({sprintf('%.0f mN·m', 1e3*N.tau_c), 'Coulomb friction τc: constant, whatever the speed'
                         sprintf('%.1f×10⁻⁵', 1e5*N.b), sprintf('viscous b in N·m·s/rad: only %.1f mN·m at full speed', 1e3*N.b*N.w0)
                         sprintf('%.1f V', N.tau_c*R_ohm/N.Kt), 'friction feed-forward τc·R/Kt the controller can add'})];
s.el{end+1} = T(CH(1), 6.4, CH(3), 0.35, sprintf('With the 20 %% point included, b = %.1f×10⁻⁵; τc barely changes.', 1e5*N.b_with20), 'size', 11, 'color', h.muted);
S{end+1} = s;

% ------------------------------------------------------------------ 10
s = slide(false, 'Breakaway needs 14 % duty, running needs 8.5 %', ...
    'Duty ramped +0.1 % every 50 ms until the shaft moved 8 counts; 8 start angles in each direction');
s.el{end+1} = P(LX, 1.75, HW, 4.0, F('testD_ramp'));
s.el{end+1} = P(HX2, 1.75, HW, 4.0, F('testD_bars'));
st = {sprintf('%.1f / %.1f %%', N.bd_fwd, N.bd_rev), 'breakaway duty, fwd / rev'
      sprintf('%.0f mN·m', 1e3*N.tau_static), sprintf('static friction (≈ %.1f V)', N.V_break)
      '≈ 5 % duty', 'stiction gap, about 0.6 V'
      'kick 14 %, hold 9 %', 'deadzone compensation'};
s.el = [s.el, stat_row(LX, 5.9, CW, 0.95, st, h)];
S{end+1} = s;

% ------------------------------------------------------------------ 11
s = slide(false, 'Coast-down gives only a rough inertia', ...
    'Bare gearmotor switched off from full speed; trial 1 of 4 usable (I2C dropouts in trials 2–3)');
s.el{end+1} = P(CH(1), CH(2), CH(3), CH(4), F('coastdown'));
s.el = [s.el, cardStack({sprintf('%.2f s · 0.5 rev', N.coast_T), 'from switch-off to standstill: too short to average the ripple'
                         sprintf('≈ %.1f×10⁻⁴ kg·m²', 1e4*N.J_coast), 'gearmotor inertia Jm from this fit; other trials spread 0.6–1.8×10⁻⁴'
                         'Cross-check', 'the spin-up of the same motor gives a cleaner value (next slide)'})];
S{end+1} = s;

% ------------------------------------------------------------------ 11b
s = slide(false, sprintf('Spin-up gives the gearmotor inertia Jm = %.2f×10⁻⁴', 1e4*N.J_spin), ...
    'First-order step fitted to the angle when 100 % is switched on (the reverse runs of the symmetry check)');
s.el{end+1} = P(CH(1), CH(2), CH(3), CH(4), F('spinup'));
s.el = [s.el, cardStack({sprintf('%.0f ms', 1e3*N.tau_m), sprintf('mechanical time constant τm, mean of %d clean runs (fit error 0.04 rad)', N.n_spin)
                         sprintf('%.2f×10⁻⁴ kg·m²', 1e4*N.J_spin), 'Jm = τm·(Kt·Ke/R + b); now used in the model and the LQR design'
                         'Agrees', sprintf('with the coast-down (%.1f×10⁻⁴). Runs with dropouts or a slack string were left out', 1e4*N.J_coast)})];
S{end+1} = s;

% ------------------------------------------------------------------ 11c
s = slide(false, ['Test A: loaded speeds sit ' gapTxt ' rad/s below the model'], ...
    '100 % duty lifting 0–800 g on the 3 mm shaft; speed from the slope of angle against time');
s.el{end+1} = P(CH(1), CH(2), CH(3)*4.4/4.9, 4.4, F('testA'));
s.el = [s.el, cardStack({sprintf('%.1f → %.1f rad/s', N.testA_w(1), N.testA_w(end)), sprintf('from 0 g to 800 g, on a straight line (R² %.2f)', N.testA_R2)
                         sprintf('%.0f vs %.0f', N.testA_slope, N.testA_slope_model), 'speed drop per N·m of load: measured vs predicted from Kt, Ke, R'
                         'Needs readings', 'no current or voltage was noted, so the gap can''t be explained yet'})];
s.el{end+1} = T(CH(1), 6.25, CH(3), 0.6, sprintf(['With the torque-test currents, Test A would give Ke ≈ %.2f V·s/rad, %.0f %% above Test C. ' ...
    'Test C agrees with itself (38.4 rad/s at 100 %% measured three times), so the model keeps it.'], N.Ke_A, 100*(N.Ke_A/N.Ke - 1)), 'size', 11, 'color', h.muted);
S{end+1} = s;

% ------------------------------------------------------------------ 12
s = slide(false, 'Motor parameters used in the model', ...
    sprintf('Output-shaft values at 12 V; forward and reverse agree within %.1f %%, so one symmetric model is used', 100*N.rev_diff));
rows = {
 'Parameter', 'Symbol', 'Value', 'Source'
 'Winding resistance', 'R', '17.5 Ω', 'multimeter'
 'Torque constant', 'Kt', sprintf('%.3f N·m/A', N.Kt), 'torque test'
 'Back-EMF constant', 'Ke', sprintf('%.3f V·s/rad', N.Ke), 'Test C'
 'Gearbox efficiency', 'η = Kt/Ke', sprintf('≈ %.2f', N.eta), 'derived'
 'No-load speed at 12 V', 'ω₀', sprintf('%.1f rad/s', N.w0), 'Test C'
 'Stall torque', 'τ stall', sprintf('≈ %.0f mN·m at %.2f A', 1e3*N.tau_stall, N.I_stall), 'torque-test line at I = V/R'
 'Coulomb / static friction', 'τc / τs', sprintf('%.0f / %.0f mN·m', 1e3*N.tau_c, 1e3*N.tau_static), 'Test C / Test D'
 'Viscous friction', 'b', '≈ 2×10⁻⁵ N·m·s/rad', 'Test C'
 'Deadzone (keep / start)', '—', sprintf('%.1f %% / %.1f %% duty', N.deadzone_kin, N.bd_fwd), 'Test C / Test D'
 'Gearmotor inertia', 'Jm', sprintf('%.2f×10⁻⁴ kg·m²', 1e4*N.J_spin), 'spin-up (coast-down agrees)'};
s.el{end+1} = TB(LX, 1.8, [3.6 2.0 3.6 2.933], 0.44, rows, h);
S{end+1} = s;

% ------------------------------------------------------------------ 13
s = slide(false, 'Arm and pendulum parameters', ...
    'SolidWorks for the arm parts; scale and ruler for the 6 mm pendulum rod');
s.el{end+1} = P(LX, 1.75, 4.6, 4.6, F('sketch_light'));
rows = {
 'Quantity', 'Value', 'Source'
 'Lr  motor axis → pendulum pivot', '0.0785 m', 'axle length'
 'mr  arm (upper part + axle)', '45.7 g', 'SolidWorks + rod'
 'Jr  arm about motor axis', '5.25×10⁻⁵ kg·m²', 'SolidWorks Iyy + rod'
 'Jm  gearmotor at output shaft', sprintf('%.2f×10⁻⁴ kg·m²', 1e4*N.J_spin), 'spin-up fit'
 'mp  pendulum rod', '27 g', 'weighed'
 'Lp / lp  length / pivot → CoM', '0.135 / 0.0675 m', 'ruler, lp = Lp/2'
 'Jp  pendulum about pivot', '1.64×10⁻⁴ kg·m²', 'm(L²/3 + r²/4)'
 'mp·Lr·lp  coupling', '1.43×10⁻⁴ kg·m²', 'derived'};
s.el{end+1} = TB(5.5, 1.85, [3.35 2.0 1.883], 0.5, rows, h);
S{end+1} = s;

% ------------------------------------------------------------------ 14
s = slide(false, 'Equations of motion (Lagrange)', ...
    'State x = [θ, α, θ′, α′] with α = 0 upright; the input is the motor voltage V');
s.el{end+1} = R(LX, 1.8, CW, 3.15, h.card);
eqs = {'M₁₁ = Jr + mp·Lr² + Jp·sin²α + Jax·cos²α,      M₁₂ = mp·Lr·lp·cos α,      M₂₂ = Jp'
       'M₁₁·θ″ + M₁₂·α″  =  τm − τf − 2(Jp − Jax)·sin α·cos α·θ′α′ + mp·Lr·lp·sin α·α′²'
       'M₁₂·θ″ + M₂₂·α″  =  (Jp − Jax)·sin α·cos α·θ′² + mp·g·lp·sin α − bp·α′'
       'τm = (Kt/R)·(V − Ke·θ′)          τf = b·θ′ + τc·sgn θ′'};
for k = 1:4
    s.el{end+1} = T(LX+0.3, 1.98 + (k-1)*0.72, CW-0.6, 0.6, eqs{k}, 'size', 18, 'font', 'Cambria', 'color', h.slate, 'valign', 'middle');
end
chk = {'Symbolic check', 'Independent derivation from rotation matrices matches the model to 1×10⁻¹⁵ over 200 random states.'
       'Linearisation check', 'Finite differences match the analytic A and B matrices to 1×10⁻¹².'
       'MATLAB files', 'furuta_dynamics.m, furuta_linear.m, derive_eom_check.m in the matlab folder.'};
kw = (CW - 2*0.3)/3;
for k = 1:3
    x = LX + (k-1)*(kw + 0.3);
    s.el{end+1} = R(x, 5.2, kw, 1.5, h.tltint);
    s.el{end+1} = T(x+0.2, 5.3, kw-0.4, 0.4, chk{k,1}, 'size', 15, 'bold', true, 'color', h.teal);
    s.el{end+1} = T(x+0.2, 5.7, kw-0.4, 0.95, chk{k,2}, 'size', 13, 'color', h.slate);
end
S{end+1} = s;

% ------------------------------------------------------------------ 15
s = slide(false, 'Upright pendulum: unstable pole at +12 rad/s', ...
    'Linearised about α = 0 with the parameters above');
s.el{end+1} = P(LX, 1.8, HW, 4.0, F('poles'));
gx = [HX2, HX2 + 2.95 + 0.0]; gw = 2.825;
cards = {sprintf('+%.0f rad/s', max(real(N.ol))), sprintf('unstable pole: %.0f ms time constant, 1 ms sampling is 80× faster', 1e3/max(real(N.ol)))
         'Rank 4', 'fully controllable from the motor voltage alone'
         sprintf('%.3f s', N.T_swing), 'predicted free-swing period with the arm held: check on the rig'
         sprintf('%.0f mN·m', 1e3*N.stall_torque), sprintf('max torque at 12 V, Kt·(V/R − I₀), against %.0f mN·m of friction', 1e3*N.tau_c)};
for k = 1:4
    x = gx(1 + mod(k-1, 2)) + 0.075*mod(k-1,2); y = 1.8 + floor((k-1)/2)*2.15;
    s.el = [s.el, stat(x, y, gw, 1.9, cards{k,1}, cards{k,2}, h.card, h)];
end
op = sort(real(N.ol));
s.el{end+1} = T(LX, 6.1, CW, 0.45, sprintf('Open-loop poles: %.1f, %.1f, %.1f, +%.1f rad/s.  With LQR: %s and %s.', ...
    op(1), op(2), op(3), op(4), plS, plF), 'size', 14, 'color', h.muted);
S{end+1} = s;

% ------------------------------------------------------------------ 16
s = slide(false, 'Discrete LQR at 1 ms', ...
    'Weights from the largest excursion we accept (Bryson''s rule), designed on the 1 ms zero-order-hold model');
rows = {'State / input', 'Largest accepted', 'Weight'
        'Arm angle θ', '0.5 rad', sprintf('Q = %.0f', N.Q(1))
        'Pendulum angle α', '0.05 rad (≈ 3°)', sprintf('Q = %.0f', N.Q(2))
        'Arm speed θ′', '10 rad/s', sprintf('Q = %.2f', N.Q(3))
        'Pendulum speed α′', '5 rad/s', sprintf('Q = %.2f', N.Q(4))
        'Motor voltage V', '8 V', sprintf('R = %.4f', N.Rw)};
s.el{end+1} = TB(LX, 1.8, [2.4 2.2 1.6], 0.5, rows, h);
s.el{end+1} = R(LX, 5.1, 6.2, 1.55, h.tltint);
s.el{end+1} = T(LX+0.2, 5.2, 5.8, 0.4, 'lqr_gains.h for the firmware', 'size', 15, 'bold', true, 'color', h.teal);
s.el{end+1} = T(LX+0.2, 5.6, 5.8, 1.0, sprintf('Gains, radians per count, volts → duty, and the %.1f V friction feed-forward, written by design_lqr.m.', N.tau_c*R_ohm/N.Kt), 'size', 13, 'color', h.slate);
s.el{end+1} = R(7.1, 1.8, 5.633, 1.55, h.card);
s.el{end+1} = T(7.3, 1.9, 5.233, 0.6, sprintf('K = [%.1f, %.1f, %.2f, %.1f]', N.Kd), 'size', 22, 'bold', true, 'font', 'Cambria', 'color', h.copper);
s.el{end+1} = T(7.3, 2.55, 5.233, 0.7, 'u = −K·x, in volts per rad and per rad/s', 'size', 13, 'color', h.muted);
s.el = [s.el, stat(7.1, 3.6, 5.633, 1.3, sprintf('%.1f V per degree', abs(N.Kd(2))*pi/180), 'of pendulum tilt: the controller is stiff', h.card, h)];
s.el = [s.el, stat(7.1, 5.15, 5.633, 1.5, [plS ',  ' plF], ...
    'closed-loop poles in rad/s: slow arm pair, fast pendulum pair', h.card, h)];
S{end+1} = s;

% ------------------------------------------------------------------ 17
s = slide(false, 'Simulated balance from a 5° start', ...
    'Nonlinear model with ±12 V limit, friction, 4096-count quantisation and the 20 ms velocity window');
s.el{end+1} = P(CH(1), CH(2), CH(3), CH(4), F('balance'));
s.el = [s.el, cardStack({sprintf('%.2f° RMS', N.sim_al_rms), 'pendulum error once settled, with every rig effect included'
                         sprintf('±%.0f° arm wobble', N.sim_th_pp/2), sprintf('slow cycle from Coulomb friction; the %.1f V feed-forward cuts it to ±%.1f°', N.tau_c*R_ohm/N.Kt, N.sim_th_pp_ff/2)
                         sprintf('Under ±%.0f V', ceil(N.sim_umax_late)), 'after the first 0.1 s; 12 V is only needed for the catch'})];
S{end+1} = s;

% ------------------------------------------------------------------ 18
s = slide(false, 'Robust to the numbers we are unsure of', ...
    'Same controller, plant changed; 5° start, 20 ms velocity window. Cells: pendulum RMS · arm peak-to-peak');
rows = {'Gearmotor Jm', sprintf('τc = %.0f mN·m', 1e3*N.rob_tc(1)), sprintf('τc = %.0f mN·m', 1e3*N.rob_tc(2))};
for i = 1:3
    rows(end+1, :) = {sprintf('%.2g×10⁻⁴ kg·m²', 1e4*N.rob_J(i)), ...
        sprintf('%.2f° · %.0f°', N.rob{i,1}), sprintf('%.2f° · %.0f°', N.rob{i,2})}; %#ok<AGROW>
end
s.el{end+1} = TB(LX, 1.85, [2.3 1.95 1.95], 0.55, rows, h);
if N.rob_ok, rtxt = 'All six cases balanced. The controller was designed for Jm = '; else, rtxt = 'Not every case balanced. Designed for Jm = '; end
s.el{end+1} = T(LX, 4.15, 6.2, 0.75, sprintf('%s%.2f×10⁻⁴ and τc = %.0f mN·m.', rtxt, 1e4*N.Jm_model, 1e3*N.tau_c), 'size', 14, 'color', h.slate);
s.el = [s.el, stat(LX, 5.1, 6.2, 1.25, sprintf('%.0f°', N.catch), sprintf('largest start angle the controller still catches (%d° falls)', ceil(N.catch) + 2), h.card, h)];
s.el{end+1} = P(HX2, 1.8, HW, 4.0, F('catch'));
s.el{end+1} = T(HX2, 5.9, HW, 0.75, sprintf('Pendulum angle after release from 10–%d°, realistic model.', ceil(N.catch) + 2), 'size', 13, 'color', h.muted);
S{end+1} = s;

% ------------------------------------------------------------------ 19
s = slide(false, 'Keep the firmware''s 20 ms velocity window', ...
    'A shorter window reacts sooner but turns single encoder counts into voltage chatter');
s.el{end+1} = P(LX, 1.8, HW + 1.2, 4.8, F('chatter'));
cx = 8.0; cwid = 4.733;
s.el = [s.el, stat(cx, 1.8, cwid, 1.5, sprintf('%.1f V  vs  %.1f V', N.dV20, N.dV5), 'voltage jump from one encoder count on α′: 20 ms vs 5 ms window', h.card, h)];
s.el = [s.el, stat(cx, 3.55, cwid, 1.5, 'Both balance', sprintf('the extra 10 ms of lag does not matter against an %.0f ms time constant', 1e3*N.tau_open), h.card, h)];
s.el = [s.el, stat(cx, 5.3, cwid, 1.3, 'No change', 'needed in firmware v2.5 for balancing', h.card, h)];
S{end+1} = s;

% ------------------------------------------------------------------ 20
s = slide(false, 'Problems solved along the way', ...
    'Most of the debugging time went into reading the encoders reliably');
ev = {'24 Nov', 'Encoder analog output dead', 'AS5600 OUT pin stuck near 3.2 V at every angle. Switched to reading RAW ANGLE over I2C (v2.3).'
      '24 Nov', 'I2C dropouts near the motor', 'Bus slowed to 100 kHz, automatic bus recovery, LOST/BACK markers in the log (v2.4).'
      '25 Nov', 'Weak magnet field', 'AGC pegged at 128. Magnet re-centred on the shaft; aim for about a 1 mm gap.'
      '26 Nov', 'Arm encoder not answering', 'Sensor, pins and breadboard checked. SDA reaches PB2 but the SCL path is open: rewiring SCL.'};
for k = 1:4
    x = LX + (k-1)*(cw + 0.3);
    s.el{end+1} = R(x, 1.85, cw, 3.55, h.card);
    s.el{end+1} = T(x+0.2, 2.0, 1.3, 0.42, ev{k,1}, 'size', 13, 'bold', true, 'color', h.slate, 'fill', h.cutint, 'align', 'center', 'valign', 'middle');
    s.el{end+1} = T(x+0.2, 2.6, cw-0.4, 0.85, ev{k,2}, 'size', 17, 'bold', true, 'color', h.slate);
    s.el{end+1} = T(x+0.2, 3.5, cw-0.4, 1.8, ev{k,3}, 'size', 14, 'color', h.slate);
end
s.el{end+1} = T(LX, 5.75, CW, 0.45, 'Firmware v2.5: both encoders every 1 ms, ±180° arm soft limit, brake key.  rig_test.c checks the wiring.', 'size', 14, 'color', h.muted);
S{end+1} = s;

% ------------------------------------------------------------------ To do: divider
s = slide(true);
s.el{end+1} = T(0.8, 2.3, 11.5, 1.2, 'To do', 'size', 54, 'bold', true, 'font', 'Cambria', 'color', h.white);
s.el{end+1} = T(0.8, 3.55, 11.5, 0.6, 'What is still missing, why it matters, and how to get it', 'size', 22, 'color', h.ondark);
s.el{end+1} = T(0.8, 4.4, 11.5, 0.9, ['Everything that could be calculated from the logs so far is in the slides above. ' ...
    'The items here need new measurements on the assembled rig.'], 'size', 15, 'color', h.copper);
S{end+1} = s;

% ------------------------------------------------------------------ To do: missing data
s = slide(false, 'Data still missing', ...
    'Blocking and essential items must be done before balancing; recommended ones tighten the model');
rows = {
 'Item', 'Why it matters', 'How to get it', 'Priority'
 'Arm encoder wiring', 'No arm angle means no control at all', 'Rewire SCL to PB2; 10 min with no dropout', 'Blocking'
 'Signs and zero', 'A wrong sign makes the controller push the wrong way', 'Turn each joint by hand while logging; note the hanging count', 'Essential'
 'Pendulum damping bp', 'The model uses a guess (1×10⁻⁵ N·m·s/rad)', 'Free swing, arm braked, 3 × 20 s; fit the decay', 'Essential'
 'Pendulum check (Jp, lp)', 'Sets the unstable pole; pivot hardware is not counted yet', sprintf('Compare the swing period with %.3f s; weigh bearing and magnet', N.T_swing), 'Essential'
 'Gearbox backlash', 'Dead travel the encoder can''t see causes a limit cycle', 'Brake the motor, rock the arm by hand, read the arm angle', 'Essential'
 'Assembled-arm inertia', 'Jm comes from the bare motor only', 'Duty steps of ±20–30 % with the pendulum hanging; fit like the spin-up', 'Recommended'
 'Test A meter readings', sprintf('Loaded speeds sit %s rad/s below the model', gapTxt), 'Repeat Test A warm, reading current and supply voltage', 'Recommended'
 'Supply voltage under load', 'Every volts → duty conversion assumes 12 V', 'Read the supply during a hard run', 'Recommended'};
s.el{end+1} = TB(LX, 1.8, [2.45 3.75 4.35 1.583], 0.52, rows, h);
S{end+1} = s;

% ------------------------------------------------------------------ To do: ordered list
s = slide(true);
s.el{end+1} = T(0.8, 0.5, 11, 0.9, 'To-do list, in order', 'size', 36, 'bold', true, 'font', 'Cambria', 'color', h.white);
nx = {'Fix the arm encoder', 'rewire SCL; run both sensors 10 minutes without a dropout'
      'Signs, zero and backlash', 'hand-turn checks while logging, motor braked for the backlash'
      'Pendulum free-swing test', sprintf('fit bp and check the %.2f s period; weigh the pivot hardware', N.T_swing)
      'Arm step test', 'fit the assembled-arm inertia, update the model, rerun design_lqr.m'
      'Balance on the rig', sprintf('lqr_gains.h into the firmware with the %.1f V feed-forward; catch by hand', N.tau_c*R_ohm/N.Kt)
      'Swing-up', 'energy-based swing-up handing over to LQR; Simulink model'
      'Repeat Test A (optional)', 'with current and voltage readings, to explain the loaded-speed gap'};
for k = 1:7
    y = 1.6 + (k-1)*0.76;
    s.el{end+1} = T(0.8, y, 0.8, 0.65, sprintf('%d', k), 'size', 26, 'bold', true, 'font', 'Cambria', 'color', h.copper, 'valign', 'middle');
    s.el{end+1} = T(1.6, y, 4.3, 0.65, nx{k,1}, 'size', 19, 'bold', true, 'color', h.white, 'valign', 'middle');
    s.el{end+1} = T(6.0, y, 6.7, 0.65, nx{k,2}, 'size', 15, 'color', h.ondark, 'valign', 'middle');
end
S{end+1} = s;

% Footers on light slides
for k = 1:numel(S)
    if ~S{k}.dark
        S{k}.el{end+1} = T(LX, 7.0, 8, 0.3, 'Furuta pendulum  ·  progress report, 26 November 2026', 'size', 10, 'color', h.muted);
        S{k}.el{end+1} = T(11.733, 7.0, 1.0, 0.3, sprintf('%d', k), 'size', 10, 'color', h.muted, 'align', 'right');
    end
end
end

% ======================================================================
function s = slide(dark, title, kicker)
C = deck_colors(); h = C.hex;
s.dark = dark; s.el = {};
if dark
    s.el{end+1} = R(0, 0, 13.333, 7.5, h.slate);
end
if nargin > 1
    s.el{end+1} = T(0.6, 0.42, 12.133, 0.7, title, 'size', 30, 'bold', true, 'font', 'Cambria', 'color', h.slate);
    s.el{end+1} = T(0.6, 1.1, 12.133, 0.45, kicker, 'size', 15, 'color', h.muted);
end
end

function e = R(x, y, w, h, fill)
e = struct('kind', 'rect', 'x', x, 'y', y, 'w', w, 'h', h, 'fill', fill);
end

function e = T(x, y, w, h, txt, varargin)
C = deck_colors();
o = struct('size', 16, 'color', C.hex.slate, 'bold', false, 'italic', false, 'font', 'Calibri', ...
           'align', 'left', 'valign', 'top', 'fill', '');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end
if ischar(txt), txt = {txt}; end
e = struct('kind', 'text', 'x', x, 'y', y, 'w', w, 'h', h, 'text', {txt}, 'o', o);
end

function e = P(x, y, w, h, file)
e = struct('kind', 'image', 'x', x, 'y', y, 'w', w, 'h', h, 'file', file);
end

function e = TB(x, y, colw, rowh, rows, h)
e = struct('kind', 'table', 'x', x, 'y', y, 'w', sum(colw), 'h', rowh*size(rows,1), ...
           'colw', colw, 'rowh', rowh, 'rows', {rows}, 'hex', h);
end

function els = stat(x, y, w, hh, big, label, fill, h)
els = {R(x, y, w, hh, fill), ...
       T(x+0.2, y+0.1, w-0.4, 0.62, big, 'size', 26, 'bold', true, 'color', h.copper), ...
       T(x+0.2, y+0.72, w-0.4, hh-0.8, label, 'size', 13, 'color', h.slate)};
end

function els = stack_cards(x, y0, w, hh, gap, items, h)
els = {};
for k = 1:size(items, 1)
    els = [els, stat(x, y0 + (k-1)*(hh+gap), w, hh, items{k,1}, items{k,2}, h.card, h)]; %#ok<AGROW>
end
end

function els = stat_row(x0, y, wtot, hh, items, h)
n = size(items, 1); gap = 0.25; w = (wtot - (n-1)*gap)/n;
els = {};
for k = 1:n
    x = x0 + (k-1)*(w + gap);
    els = [els, {R(x, y, w, hh, h.card), ...
                 T(x+0.15, y+0.04, w-0.3, 0.45, items{k,1}, 'size', 19, 'bold', true, 'color', h.copper), ...
                 T(x+0.15, y+0.48, w-0.3, hh-0.5, items{k,2}, 'size', 12, 'color', h.slate)}]; %#ok<AGROW>
end
end
