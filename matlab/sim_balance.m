%SIM_BALANCE  Discrete LQR balancing the nonlinear Furuta model with the
% real-world effects of the rig:
%   - 1 ms zero-order-hold control, +/-12 V saturation
%   - Coulomb + viscous arm friction, pendulum pivot damping
%   - AS5600 quantisation (4096 counts/rev)
%   - velocity from a W-sample window difference (firmware uses W = 20)
%   - plant parameters different from the ones the controller was designed on
% Run design_lqr.m first.

clear; load('lqr_result.mat', 'Kd', 'p');
if ~exist('figs', 'dir'), mkdir figs; end
d2r = pi/180;

base.tf = 5; base.nsub = 10; base.friction = true; base.quant = true;
base.W = 20; base.ff = false; base.ideal = false;

% ---------------- 1. ideal vs realistic, firmware window ----------------
x0 = [0; 5*d2r; 0; 0];
o = base; o.ideal = true; o.friction = false; o.quant = false;
r_ideal = run_balance(p, Kd, x0, o);
r_w20   = run_balance(p, Kd, x0, base);
o = base; o.W = 5;  r_w5 = run_balance(p, Kd, x0, o);
o = base; o.W = 5; o.ff = true; r_w5ff = run_balance(p, Kd, x0, o);

fprintf('\n=== Balance from alpha0 = 5 deg, nominal plant ===\n');
report('ideal (exact state, no friction)', r_ideal);
report('realistic, W = 20 ms (firmware now)', r_w20);
report('realistic, W = 5 ms', r_w5);
report('realistic, W = 5 ms + Coulomb FF', r_w5ff);

fig = figure('Visible', 'off', 'Position', [0 0 900 700]);
runs = {r_ideal, r_w20, r_w5, r_w5ff};
names = {'ideal', 'W=20 ms', 'W=5 ms', 'W=5 ms + FF'};
subplot(3,1,1); hold on; for k = 1:4, plot(runs{k}.t, runs{k}.x(2,:)/d2r); end
ylabel('\alpha [deg]'); grid on; legend(names); title('Balance from \alpha_0 = 5^\circ');
subplot(3,1,2); hold on; for k = 1:4, plot(runs{k}.t, runs{k}.x(1,:)/d2r); end
ylabel('\theta [deg]'); grid on;
subplot(3,1,3); hold on; for k = 1:4, plot(runs{k}.t, runs{k}.u); end
ylabel('V [V]'); xlabel('t [s]'); grid on;
print(fig, '-dpng', '-r110', fullfile('figs', 'balance_nominal.png'));

% ---------------- 2. robustness to parameter error ----------------------
fprintf('\n=== Robustness (plant differs from design), alpha0 = 5 deg ===\n');
fprintf('%-6s %-8s %-8s %-6s | %-28s\n', 'W[ms]', 'Jm', 'tau_c', 'bp', 'result');
Jm_set = [0.6e-4 0.81e-4 1.8e-4];  tc_set = [0.011 0.020];  bp_set = [1e-5 1e-4];
for W = [20 5]
  for Jm = Jm_set
    for tc = tc_set
      for bp = bp_set
        pp = p; pp.Jm = Jm; pp.Jr = pp.Jr_arm + Jm; pp.tau_c = tc; pp.bp = bp;
        o = base; o.W = W;
        r = run_balance(pp, Kd, x0, o);
        fprintf('%-6d %-8.1e %-8.3f %-6.0e | %s\n', W, Jm, tc, bp, summary(r));
      end
    end
  end
end

% ---------------- 3. largest catchable initial angle --------------------
fprintf('\n=== Largest alpha0 caught (nominal plant, realistic) ===\n');
for W = [20 5]
    o = base; o.W = W; lo = 0; hi = 60;
    for it = 1:10
        a = (lo+hi)/2;
        r = run_balance(p, Kd, [0; a*d2r; 0; 0], o);
        ok = r.ok && r.al_rms < 2;            % must actually settle upright
        if ok, lo = a; else, hi = a; end
    end
    fprintf('  W = %2d ms : %.1f deg\n', W, lo);
end
fprintf('\nPlot: figs/balance_nominal.png\n');

% ========================================================================
function s = summary(r)
if r.ok
    s = sprintf('OK  a_rms %.2f deg, th p-p %.0f deg, |V|max %.1f', r.al_rms, r.th_pp, r.umax);
else
    s = sprintf('FAIL (%s at t=%.2f s)', r.fail, r.t(end));
end
end

function report(name, r)
fprintf('  %-38s %s\n', name, summary(r));
end
