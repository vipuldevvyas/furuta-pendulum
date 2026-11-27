%MAKE_REPORT_FIGS  Re-processes every bench test and the simulation, and
% writes the graphs used in the progress-report deck to report\figs\.
% Computed numbers are saved to report_numbers.mat for build_deck.m.

clear; close all;
here = fileparts(mfilename('fullpath'));
root = fullfile(here, '..', '..');            % project folder
addpath(fullfile(here, '..'));                % model functions
figdir = fullfile(here, 'figs'); if ~exist(figdir, 'dir'), mkdir(figdir); end

C = deck_colors();
N = struct();                                  % numbers for the deck

% =====================================================================
% 1. Torque test (hanging mass on the 3 mm output shaft, 12.1 V)
% =====================================================================
m_g = [0:50:800, 936, 1117];
I_A = [0.06 0.07 0.08 0.09 0.10 0.11 0.11 0.12 0.13 0.14 0.16 0.17 0.19 0.19 0.20 0.22 0.24 0.27 0.33];
r = 0.003; g = 9.81;
tau = m_g/1000*g*r;
use = 1:19;                                    % all points, up to the max load 1117 g
pI = polyfit(tau(use), I_A(use), 1);          % current is the measured variable
N.Kt = 1/pI(1); N.I0 = pI(2); N.tau_fric = N.Kt*N.I0;
pf = [N.Kt, -N.tau_fric];                      % tau = Kt*I - tau_fric (slope-intercept)
N.R_meas = 17.5; N.V_tt = 12.1;                % multimeter winding R, test supply
N.I_stall = N.V_tt/N.R_meas;                   % stall current V/R
N.tau_stall = polyval(pf, N.I_stall);          % max torque from the line at I_stall
yfit = polyval(pf, I_A(use)); N.Kt_R2 = 1 - sum((tau(use)-yfit).^2)/sum((tau(use)-mean(tau(use))).^2);

[fig, ax] = new_fig(7.9, 4.9);
Ix = linspace(N.I0, N.I_stall, 50);
plot(ax, Ix, 1e3*polyval(pf, Ix), '--', 'Color', C.teal, 'LineWidth', 1.6);
plot(ax, I_A(use), 1e3*tau(use), 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
plot(ax, N.I_stall, 1e3*N.tau_stall, 's', 'MarkerFaceColor', C.slate, 'MarkerEdgeColor', C.slate, 'MarkerSize', 9);
text(ax, N.I_stall-0.01, 1e3*N.tau_stall+5, sprintf('max (stall) torque\n%.0f mN·m at I = V/R = %.2f A', 1e3*N.tau_stall, N.I_stall), ...
     'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'FontSize', 12, 'Color', C.slate);
text(ax, 0.26, 18, sprintf('\\tau = %.3f·I − %.4f\nR^2 = %.3f', N.Kt, N.tau_fric, N.Kt_R2), 'FontSize', 12, 'Color', C.teal);
xlabel(ax, 'Motor current I [A]'); ylabel(ax, 'Output torque \tau = m·g·r [mN·m]');
xlim(ax, [0 0.7]); ylim(ax, [0 95]);
legend(ax, {'linear fit, all points', 'measured, 0–1117 g'}, 'Location', 'northwest', 'Box', 'off');
save_fig(fig, figdir, 'torque_test');

% =====================================================================
% 2. Test C - no-load duty sweep
% =====================================================================
duty = 20:10:100;
w    = [4.57 9.33 13.33 17.35 21.30 25.27 30.06 34.18 38.35];
Ic   = [0.077 0.0881 0.09 0.0895 0.0907 0.091 0.092 0.095 0.093];
ok   = duty ~= 90;                             % 90 %: I2C dropouts
Vs = 12; R = 17.5;

p1 = polyfit(duty(ok), w(ok), 1); N.deadzone_kin = -p1(2)/p1(1);
E  = duty/100*Vs - Ic*R;
p2 = polyfit(w(ok), E(ok), 1); N.Ke = p2(1); N.Ke_off = p2(2);
N.Ke_R2 = 1 - sum((E(ok)-polyval(p2,w(ok))).^2)/sum((E(ok)-mean(E(ok))).^2);
N.w0 = w(end); N.eta = N.Kt/N.Ke;
tf_ = N.Kt*Ic;
okf = ok & duty ~= 20;                         % 20 % reading sits below the trend
p3 = polyfit(w(okf), tf_(okf), 1); N.b = p3(1); N.tau_c = p3(2);
p3all = polyfit(w(ok), tf_(ok), 1); N.b_with20 = p3all(1);
N.emf_damp = N.Kt*N.Ke/R;

[fig, ax] = new_fig(5.9, 4.0);
dx = linspace(N.deadzone_kin, 100, 20);
plot(ax, dx, polyval(p1, dx), '--', 'Color', C.teal, 'LineWidth', 1.6);
plot(ax, duty(ok), w(ok), 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
plot(ax, duty(~ok), w(~ok), 'o', 'MarkerEdgeColor', C.muted, 'MarkerSize', 8, 'LineWidth', 1.2);
plot(ax, N.deadzone_kin, 0, 'v', 'MarkerFaceColor', C.slate, 'MarkerEdgeColor', C.slate, 'MarkerSize', 8);
text(ax, N.deadzone_kin+3, 2, sprintf('deadzone %.1f %%', N.deadzone_kin), 'FontSize', 12, 'Color', C.slate);
xlabel(ax, 'PWM duty [%]  (12 V supply)'); ylabel(ax, 'Steady speed \omega [rad/s]');
xlim(ax, [0 105]); ylim(ax, [0 42]);
legend(ax, {'linear fit', 'measured', '90 % (I2C dropouts)'}, 'Location', 'northwest', 'Box', 'off');
save_fig(fig, figdir, 'testC_speed_duty');

[fig, ax] = new_fig(5.9, 4.0);
wx = linspace(0, 40, 20);
plot(ax, wx, polyval(p2, wx), '--', 'Color', C.teal, 'LineWidth', 1.6);
plot(ax, w(ok), E(ok), 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
text(ax, 2, 9.5, sprintf('K_e = %.3f V·s/rad\nR^2 = %.4f', N.Ke, N.Ke_R2), 'FontSize', 12, 'Color', C.teal);
xlabel(ax, 'Steady speed \omega [rad/s]'); ylabel(ax, 'Back-EMF  D·V_s − I·R [V]');
xlim(ax, [0 42]); ylim(ax, [-0.5 11.5]);
save_fig(fig, figdir, 'testC_backemf');

[fig, ax] = new_fig(7.9, 4.9);
plot(ax, wx, 1e3*polyval(p3, wx), '--', 'Color', C.teal, 'LineWidth', 1.6);
plot(ax, w(okf), 1e3*tf_(okf), 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
plot(ax, w(duty == 20), 1e3*tf_(duty == 20), 'o', 'MarkerEdgeColor', C.muted, 'MarkerSize', 8, 'LineWidth', 1.2);
text(ax, w(1)+1, 1e3*tf_(1) - 0.6, '20 % (excluded)', 'FontSize', 11, 'Color', C.muted);
yline(ax, 1e3*N.tau_c, ':', 'Color', C.muted, 'LineWidth', 1.2);
text(ax, 14, 1e3*N.tau_c - 0.8, sprintf('\\tau_c = %.1f mN·m (Coulomb, intercept)', 1e3*N.tau_c), 'FontSize', 12, 'Color', C.slate);
text(ax, 20, 9.5, sprintf('slope b = %.1e N·m·s/rad', N.b), 'FontSize', 12, 'Color', C.teal);
xlabel(ax, 'Steady speed \omega [rad/s]'); ylabel(ax, 'Friction torque K_t·I [mN·m]');
xlim(ax, [0 42]); ylim(ax, [0 16]);
save_fig(fig, figdir, 'testC_friction');

% Raw sweep log
L = read_log(fullfile(root, 'test c', 'testC_20261124_160109.csv'));
t = (L.d(:,2) - L.d(1,2))/1000;  om = abs(L.d(:,5))/1000;  du = abs(L.d(:,6))/10;
om_s = movmedian(om, 100);                     % 1 s median: hides magnet ripple
gap = [false; diff(t) > 0.5];                  % log pauses between runs
t = insert_nan(t, gap); om_s = insert_nan(om_s, gap); du = insert_nan(du, gap);
[fig, ax] = new_fig(7.9, 4.9);
yyaxis(ax, 'left');  plot(ax, t, om_s, '-', 'Color', C.copper, 'LineWidth', 1.1);
ylabel(ax, '\omega [rad/s]  (1 s median)'); ax.YColor = C.copper; ylim(ax, [0 45]);
yyaxis(ax, 'right'); plot(ax, t, du, '-', 'Color', C.teal, 'LineWidth', 1.6);
ylabel(ax, 'PWM duty [%]'); ax.YColor = C.teal; ylim(ax, [0 112]);
xlabel(ax, 'Time [s]'); xlim(ax, [0 max(t)]);
text(ax, 480, 95, '90 % runs: sensor dropouts', 'FontSize', 11, 'Color', C.muted, 'HorizontalAlignment', 'center');
save_fig(fig, figdir, 'testC_raw');
N.testC_raw_minutes = t(end)/60;

% =====================================================================
% 3. Test D - breakaway ramps (+1 permille / 50 ms)
% =====================================================================
fw = [143 142 145 146 130 147 140 142]/10;
rv = [134 139 136 133 137 136 139 141]/10;
N.bd_fwd = mean(fw); N.bd_rev = mean(rv); N.bd_fwd_sd = std(fw); N.bd_rev_sd = std(rv);
N.V_break = mean([fw rv])/100*Vs; N.tau_static = N.Kt*N.V_break/R;

L = read_log(fullfile(root, 'test d', 'testD_20261124_170815.csv'));
i0 = find(contains(L.c, 'BREAKAWAY START dir=1'), 1); i1 = find(contains(L.c, 'BREAKAWAY dir=1'), 1);
seg = L.ci(i0)+1 : L.ci(i1);
ts = (L.d(seg,2) - L.d(seg(1),2))/1000;
[fig, ax] = new_fig(5.9, 4.0);
yyaxis(ax, 'left');  plot(ax, ts, L.d(seg,6)/10, '-', 'Color', C.teal, 'LineWidth', 1.6);
ylabel(ax, 'PWM duty [%]'); ax.YColor = C.teal; ylim(ax, [0 16]);
yyaxis(ax, 'right'); plot(ax, ts, abs(L.d(seg,4) - L.d(seg(1),4)), '-', 'Color', C.copper, 'LineWidth', 1.6);
yline(ax, 8, ':', 'Color', C.copper, 'LineWidth', 1.2);
text(ax, 0.2, 8.6, '"moved" threshold: 8 counts', 'FontSize', 11, 'Color', C.copper);
ylabel(ax, '|Shaft movement| [counts]'); ax.YColor = C.copper; ylim(ax, [0 12]);
xlabel(ax, 'Time [s]'); xlim(ax, [0 ts(end)]);
save_fig(fig, figdir, 'testD_ramp');

[fig, ax] = new_fig(5.9, 4.0);
ang = 0:45:315;
b = bar(ax, ang, [fw; rv]', 0.8, 'EdgeColor', 'none');
b(1).FaceColor = C.copper; b(2).FaceColor = C.teal;
yline(ax, N.deadzone_kin, '--', 'Color', C.slate, 'LineWidth', 1.4);
xlabel(ax, 'Shaft angle at start [deg]'); ylabel(ax, 'Breakaway duty [%]');
ylim(ax, [0 19]); xlim(ax, [-30 345]); xticks(ax, ang);
legend(ax, {'forward', 'reverse', sprintf('keeps turning (%.1f %%)', N.deadzone_kin)}, ...
       'Location', 'north', 'Orientation', 'horizontal', 'Box', 'off');
save_fig(fig, figdir, 'testD_bars');

% =====================================================================
% 4. Coast-down (bare gearmotor, trial 1)
% =====================================================================
L = read_log(fullfile(root, 'test c', 'testC_20261124_164614.csv'));
d1 = L.d(L.d(:,1) == 1, :);
running = abs(d1(:,6)) > 0;
k_stop = find(running, 1, 'last') + 1;
if isempty(k_stop) || k_stop > size(d1,1) || all(running)
    [~, k_stop] = max(abs(d1(:,5)));      % fall back: peak speed
end
tt = (d1(:,2) - d1(k_stop,2))/1000;  ww = abs(d1(:,5))/1000;
win = tt >= -0.3 & tt <= 0.6;
coast = tt >= 0 & ww > 3 & tt < 0.4;
pc = polyfit(tt(coast), ww(coast), 1);
N.coast_w0 = ww(k_stop); N.coast_decel = -pc(1);
N.coast_T = N.coast_w0/N.coast_decel;
N.J_coast = (N.tau_c + N.b*N.coast_w0/2)/N.coast_decel;
[fig, ax] = new_fig(7.9, 4.9);
plot(ax, tt(win), ww(win), '.-', 'Color', C.copper, 'LineWidth', 1.2, 'MarkerSize', 10);
tx = linspace(0, N.coast_T, 10);
plot(ax, tx, max(polyval(pc, tx), 0), '--', 'Color', C.teal, 'LineWidth', 1.6);
xline(ax, 0, ':', 'Color', C.slate, 'LineWidth', 1.2);
text(ax, 0.01, 55, 'motor switched off (coast)', 'FontSize', 12, 'Color', C.slate);
text(ax, 0.15, 25, sprintf('average deceleration %.0f rad/s^2', N.coast_decel), 'FontSize', 12, 'Color', C.teal);
text(ax, -0.29, 3, 'ripple before switch-off = magnet runout', 'FontSize', 11, 'Color', C.muted);
xlabel(ax, 'Time from switch-off [s]'); ylabel(ax, '\omega [rad/s]  (20 ms window)');
ylim(ax, [0 60]); xlim(ax, [-0.3 0.6]);
save_fig(fig, figdir, 'coastdown');

% =====================================================================
% 4b. Spin-up time constant -> gearmotor inertia (100 % reverse runs)
% =====================================================================
Rs = spinup_tau(fullfile(root, 'test c', 'testC_20261124_163527.csv'), {'REVERSE'});
Rs = Rs([Rs.rmse] < 0.06);                     % clean steps only
N.tau_m = mean([Rs.tau]); N.n_spin = numel(Rs);
N.J_spin = N.tau_m*(N.Kt*N.Ke/R + N.b);        % tau_m = J / (Kt*Ke/R + b)
r1 = Rs(1);
[fig, ax] = new_fig(7.9, 4.9);
wd = gradient(r1.th, r1.t);                    % speed from angle
tm = linspace(0, 0.6, 300);
wm = r1.w_ss*(1 - exp(-max(tm - r1.gt0, 0)/r1.tau));
plot(ax, r1.t, wd, 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 6);
plot(ax, tm, wm, '-', 'Color', C.teal, 'LineWidth', 1.8);
xline(ax, r1.gt0 + r1.tau, ':', 'Color', C.slate, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax, r1.gt0 + r1.tau + 0.01, 8, sprintf('\\tau_m = %.0f ms', 1e3*r1.tau), 'FontSize', 12, 'Color', C.slate);
xlabel(ax, 'Time from switch-on [s]'); ylabel(ax, '\omega [rad/s]  (from angle)');
xlim(ax, [0 0.6]); ylim(ax, [0 50]);
legend(ax, {'measured, 100 % reverse run', 'first-order fit to the angle'}, 'Location', 'southeast', 'Box', 'off');
save_fig(fig, figdir, 'spinup');

% Reverse check at 100 %
N.w_rev = mean(steady_speeds(fullfile(root, 'test c', 'testC_20261124_163527.csv'), 'REVERSE'));
N.w_fwd = w(end);
N.rev_diff = abs(N.w_rev - N.w_fwd)/N.w_fwd;

% =====================================================================
% 4c. Test A - loaded speed at 100 % duty, masses 0..800 g
% =====================================================================
fa = dir(fullfile(root, 'test a', 'testA_20261124_15*.csv'));
fa = fa(cellfun(@(n) str2double(n(16:19)) >= 1522, {fa.name}));   % the 9 Test A files, in order
mA = (0:100:800);  tauA = mA/1000*g*r;
wA = zeros(size(mA));
for k = 1:numel(fa)
    [wk, ik] = steady_speeds(fullfile(fa(k).folder, fa(k).name));
    wA(k) = sum(wk.*[ik.dur].')/sum([ik.dur]);
end
IA = I_A(1:2:17);                               % torque-test currents at the same masses
pA = polyfit(tauA, wA, 1);
N.testA_w = wA; N.testA_slope = -pA(1); N.testA_w0 = pA(2);
N.testA_slope_model = R/(N.Kt*N.Ke);
N.testA_w0_model = (12.1 - N.I0*R)/N.Ke;
N.Ke_A = mean((12.1 - IA*R)./wA);
N.testA_R2 = 1 - sum((wA - polyval(pA, tauA)).^2)/sum((wA - mean(wA)).^2);
[fig, ax] = new_fig(7.9, 4.9);
tx = linspace(0, 0.026, 20);
plot(ax, 1e3*tx, (12.1 - R*(N.I0 + tx/N.Kt))/N.Ke, '--', 'Color', C.teal, 'LineWidth', 1.6);
plot(ax, 1e3*tx, polyval(pA, tx), '-', 'Color', C.copper, 'LineWidth', 1.2);
plot(ax, 1e3*tauA, wA, 'o', 'MarkerFaceColor', C.copper, 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
for k = [1 5 9]
    text(ax, 1e3*tauA(k), wA(k) - 1.6, sprintf('%d g', mA(k)), 'FontSize', 11, 'Color', C.muted, 'HorizontalAlignment', 'center');
end
xlabel(ax, 'Load torque m·g·r [mN·m]'); ylabel(ax, 'Steady speed at 100 % duty [rad/s]');
xlim(ax, [-1 26]); ylim(ax, [0 45]);
legend(ax, {'model from Test C + torque test (12.1 V)', 'line through Test A', 'Test A measured'}, 'Location', 'southwest', 'Box', 'off');
save_fig(fig, figdir, 'testA');

% =====================================================================
% 5. Model, LQR and simulation
% =====================================================================
p = furuta_params();
[A, B] = furuta_linear(p);
lq = load(fullfile(here, '..', 'lqr_result.mat'), 'Kd', 'Q', 'R');
Kd = lq.Kd;
sysd = c2d(ss(A, B, eye(4), 0), p.Ts, 'zoh');
cl_s = log(eig(sysd.A - sysd.B*Kd))/p.Ts;
ol = eig(A);
N.ol = ol; N.cl = cl_s; N.Kd = Kd; N.Q = diag(lq.Q).'; N.Rw = lq.R;
N.T_swing = 2*pi*sqrt(p.Jp/(p.mp*p.g*p.lp));

[fig, ax] = new_fig(5.9, 4.0);
xline(ax, 0, '-', 'Color', C.grid, 'LineWidth', 1, 'HandleVisibility', 'off'); yline(ax, 0, '-', 'Color', C.grid, 'LineWidth', 1, 'HandleVisibility', 'off');
plot(ax, real(ol), imag(ol), 'x', 'Color', C.copper, 'MarkerSize', 13, 'LineWidth', 2.2);
plot(ax, real(cl_s), imag(cl_s), 'o', 'MarkerFaceColor', C.teal, 'MarkerEdgeColor', 'w', 'MarkerSize', 9);
text(ax, 12, 6, '+12 (unstable)', 'FontSize', 12, 'Color', C.copper, 'HorizontalAlignment', 'center');
xlabel(ax, 'Real part [1/s]'); ylabel(ax, 'Imaginary part [rad/s]');
xlim(ax, [-75 20]); ylim(ax, [-50 50]);
legend(ax, {'open loop', 'with LQR'}, 'Location', 'southeast', 'Box', 'off');
save_fig(fig, figdir, 'poles');

base.tf = 5; base.nsub = 10; base.friction = true; base.quant = true;
base.W = 20; base.ff = false; base.ideal = false;
d2r = pi/180; x0 = [0; 5*d2r; 0; 0];
o = base; o.ideal = true; o.friction = false; o.quant = false;
ri  = run_balance(p, Kd, x0, o);
r20 = run_balance(p, Kd, x0, base);
o = base; o.W = 5; r5 = run_balance(p, Kd, x0, o);
o = base; o.ff = true; rff = run_balance(p, Kd, x0, o);
N.sim_al_rms = r20.al_rms; N.sim_th_pp = r20.th_pp; N.sim_th_pp_ff = rff.th_pp;
N.sim_umax_late = max(abs(r20.u(r20.t > 0.1)));
N.dV20 = abs(Kd(4))*p.q/(20*p.Ts); N.dV5 = abs(Kd(4))*p.q/(5*p.Ts);
N.tau_open = 1/max(real(ol));
N.stall_torque = p.Kt*(p.Vsup/p.R - p.I0);     % torque-test line at I = V/R
N.Jm_model = p.Jm;

% Largest initial tilt that is still caught
lo = 0; hi = 60;
for it = 1:9
    a = (lo + hi)/2;
    rk = run_balance(p, Kd, [0; a*d2r; 0; 0], setfield(base, 'tf', 3)); %#ok<SFLD>
    if rk.ok && rk.al_rms < 2, lo = a; else, hi = a; end
end
N.catch = lo;

% Robustness: plant J_m and Coulomb friction changed, controller unchanged
Jset = [0.6e-4 0.81e-4 1.8e-4]; tset = [0.011 0.020];
N.rob_J = Jset; N.rob_tc = tset; N.rob = cell(3, 2); N.rob_ok = true;
for i = 1:3
    for j = 1:2
        pp = p; pp.Jm = Jset(i); pp.Jr = pp.Jr_arm + Jset(i); pp.tau_c = tset(j);
        rk = run_balance(pp, Kd, x0, base);
        N.rob{i,j} = [rk.al_rms rk.th_pp];
        N.rob_ok = N.rob_ok && rk.ok;
    end
end

[fig, ~] = new_fig(7.9, 4.9, false);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); style_ax(ax);
plot(ax, ri.t, ri.x(2,:)/d2r, 'Color', C.muted, 'LineWidth', 1.4); plot(ax, r20.t, r20.x(2,:)/d2r, 'Color', C.copper, 'LineWidth', 1.2);
ylabel(ax, '\alpha [deg]'); ylim(ax, [-2 6]); xticklabels(ax, {});
legend(ax, {'ideal (exact state, no friction)', 'realistic (rig effects)'}, 'Location', 'northeast', 'Box', 'off');
ax = nexttile(tl); style_ax(ax);
plot(ax, ri.t, ri.x(1,:)/d2r, 'Color', C.muted, 'LineWidth', 1.4); plot(ax, r20.t, r20.x(1,:)/d2r, 'Color', C.copper, 'LineWidth', 1.2);
ylabel(ax, '\theta [deg]'); xticklabels(ax, {});
ax = nexttile(tl); style_ax(ax);
plot(ax, ri.t, ri.u, 'Color', C.muted, 'LineWidth', 1.4); plot(ax, r20.t, r20.u, 'Color', C.copper, 'LineWidth', 0.8);
ylabel(ax, 'V [V]'); xlabel(ax, 'Time [s]'); ylim(ax, [-13 13]);
save_fig(fig, figdir, 'balance');

[fig, ~] = new_fig(5.9, 4.0, false);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); style_ax(ax);
plot(ax, r20.t, r20.u, 'Color', C.copper, 'LineWidth', 0.8); ylabel(ax, 'V [V]'); ylim(ax, [-8 8]); xlim(ax, [1 3]);
title(ax, '20 ms velocity window (firmware now)', 'FontWeight', 'normal', 'FontSize', 12, 'Color', C.slate); xticklabels(ax, {});
ax = nexttile(tl); style_ax(ax);
plot(ax, r5.t, r5.u, 'Color', C.teal, 'LineWidth', 0.8); ylabel(ax, 'V [V]'); ylim(ax, [-8 8]); xlim(ax, [1 3]);
title(ax, '5 ms velocity window', 'FontWeight', 'normal', 'FontSize', 12, 'Color', C.slate); xlabel(ax, 'Time [s]');
save_fig(fig, figdir, 'chatter');

[fig, ax] = new_fig(5.9, 4.0);
a0s = [10 20 floor(N.catch) ceil(N.catch) + 2]; cols = {C.teal, C.slate, C.copper, C.muted};
for k = 1:numel(a0s)
    rk = run_balance(p, Kd, [0; a0s(k)*d2r; 0; 0], setfield(base, 'tf', 2)); %#ok<SFLD>
    plot(ax, rk.t, rk.x(2,:)/d2r, 'Color', cols{k}, 'LineWidth', 1.6);
end
ylabel(ax, '\alpha [deg]'); xlabel(ax, 'Time [s]'); ylim(ax, [-40 40]); xlim(ax, [0 1.2]);
legend(ax, compose('\\alpha_0 = %d°', a0s), 'Location', 'northeast', 'Box', 'off');
save_fig(fig, figdir, 'catch');

% Sketches
furuta_sketch(fullfile(figdir, 'sketch_dark.png'), true, C);
furuta_sketch(fullfile(figdir, 'sketch_light.png'), false, C);

save(fullfile(here, 'report_numbers.mat'), 'N');
disp(N);

% =====================================================================
function L = read_log(f)
% Data rows (numeric CSV) + comment lines with the data index they follow.
lines = splitlines(fileread(f));
nc = cellfun(@(s) sum(s == ','), lines);
isd = ~cellfun(@isempty, regexp(lines, '^-?\d+,', 'once')) & (nc == 5 | nc == 8);
dl = lines(isd);
ncol = nc(find(isd, 1)) + 1;
dl = dl(nc(isd) == ncol - 1);
L.d = reshape(sscanf(strjoin(dl, ','), '%f,'), ncol, []).';
isc = startsWith(lines, '#');
L.c = lines(isc);
cum = cumsum(isd);
L.ci = cum(isc);              % number of data rows before each comment
end

function y = insert_nan(x, gap)
% Put a NaN before every index where gap is true (breaks plotted lines).
idx = find(gap);
y = x;
for k = numel(idx):-1:1
    y = [y(1:idx(k)-1); NaN; y(idx(k):end)];
end
end

function [fig, ax] = new_fig(w, h, withAx)
if nargin < 3, withAx = true; end
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'inches', 'Position', [0.5 0.5 w h]);
ax = [];
if withAx, ax = axes(fig); style_ax(ax); end
end

function style_ax(ax)
C = deck_colors();
hold(ax, 'on'); box(ax, 'off'); grid(ax, 'on');
ax.FontName = 'Calibri'; ax.FontSize = 13;
ax.GridColor = C.grid; ax.GridAlpha = 1; ax.XColor = C.slate; ax.YColor = C.slate;
ax.LineWidth = 0.8;
end

function save_fig(fig, figdir, name)
set(fig, 'PaperUnits', 'inches', 'PaperPosition', [0 0 fig.Position(3:4)], 'PaperSize', fig.Position(3:4));
print(fig, fullfile(figdir, [name '.png']), '-dpng', '-r200');
close(fig);
end
