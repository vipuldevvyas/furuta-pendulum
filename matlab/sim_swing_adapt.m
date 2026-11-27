%SIM_SWING_ADAPT  Adaptive swing-up + LQR catch (the law used in firmware v3.1)
%  Swing: theta_ref = -s*A,  s = sign(alpha_dot*cos(alpha))   (s = +1 at 0)
%         V = KP*(theta_ref - theta) - KD*theta_dot, |V| <= 12
%         A starts at A0. Every half swing (s flips) the peak height reached
%         is compared with the previous one; if it did not grow by >= 2 deg,
%         A += A_STEP (up to A_CAP). Near the top (energy within FE of
%         upright) A is scaled down so the pendulum arrives slowly.
%  Catch: LQR when |alpha| <= 15 deg, |alpha_dot| <= ALD_MAX, |theta| < 120 deg
clear; load('lqr_result.mat', 'Kd', 'p'); d2r = pi/180;

P.A0 = 40*d2r; P.A_STEP = 8*d2r; P.A_CAP = 100*d2r; P.KP = 40; P.KD = 0.4;
P.FE = 0.08; P.ALD_MAX = 6; P.EOFF = 0.03;

fprintf('\nAdaptive swing-up: A0 %.0f, step %.0f, cap %.0f deg, KP %g, KD %g, FE %g, ald_max %g\n', ...
        P.A0/d2r, P.A_STEP/d2r, P.A_CAP/d2r, P.KP, P.KD, P.FE, P.ALD_MAX);
fprintf('%-8s %-9s | %s\n', 'tau_c', 'Jm', 'result');
okN = 0; n = 0;
for tc = [0.008 0.011 0.018 0.025 0.030 0.035]
  for Jm = [0.6e-4 0.81e-4 1.8e-4]
    pp = p; pp.tau_c = tc; pp.Jm = Jm; pp.Jr = pp.Jr_arm + Jm;
    r = runA(pp, Kd, P, tc == 0.025 && Jm == 0.81e-4);
    fprintf('%-8.3f %-9.1e | %s\n', tc, Jm, r.txt);
    okN = okN + r.ok; n = n + 1;
  end
end
fprintf('\n%d of %d cases swung up, caught and held 5 s\n', okN, n);

function r = runA(pp, K, P, doPlot)
Ts = pp.Ts; nsub = 10; h = Ts/nsub; W = 20; N = round(25/Ts); q = pp.q; d2r = pi/180;
x = [0; pi - 0.5*d2r; 0; 0]; qz = @(a) round(a/q)*q;
thH = repmat(qz(x(1)), W+1, 1); alH = repmat(qz(x(2)), W+1, 1);
mgl2 = 2*pp.mp*pp.g*pp.lp;
mode = 1; thRef = 0; A = P.A0; dPrev = 1; peak = 0; lastPeak = 0;
r.ok = false; r.t = NaN; thmax = 0; L = zeros(2, N); U = zeros(1, N);
for k = 1:N
    thm = qz(x(1)); alm = qz(x(2)); alw = mod(alm + pi, 2*pi) - pi;
    thH = [thH(2:end); thm]; alH = [alH(2:end); alm];
    thd = (thH(end)-thH(1))/(W*Ts); ald = (alH(end)-alH(1))/(W*Ts);
    if mode == 1 && abs(alw) <= 15*d2r && abs(ald) <= P.ALD_MAX && abs(thm) < 120*d2r
        mode = 2; thRef = thm; r.t = k*Ts;
    end
    if mode == 1
        E = 0.5*pp.Jp*ald^2 + pp.mp*pp.g*pp.lp*(cos(alw) - 1);
        s = ald*cos(alw); if s >= 0, s = 1; else, s = -1; end
        peak = max(peak, pi - abs(alw));                  % height from down
        d = sign(ald); if d == 0, d = dPrev; end
        if d ~= dPrev                                      % turning point = half swing done
            if peak < 170*d2r && peak < lastPeak + 2*d2r, A = min(P.A_CAP, A + P.A_STEP); end
            lastPeak = peak; peak = 0; dPrev = d;
        end
        % energy regulation: pump while below upright energy, brake above it
        Aeff = A*min(1, max(-1, (P.EOFF*mgl2 - E)/(P.FE*mgl2)));
        u = P.KP*(-s*Aeff - thm) - P.KD*thd;
        u = max(-12, min(12, u));
    else
        if abs(alw) > 30*d2r, r.txt = sprintf('FELL after catch (caught %.1f s)', r.t); return; end
        thRef = sign(thRef)*max(0, abs(thRef) - 0.3*Ts);
        u = max(-12, min(12, -K*[thm - thRef; alw; thd; ald]));
    end
    for ss = 1:nsub
        k1 = furuta_dynamics(x, u, pp); k2 = furuta_dynamics(x+h/2*k1, u, pp);
        k3 = furuta_dynamics(x+h/2*k2, u, pp); k4 = furuta_dynamics(x+h*k3, u, pp);
        x = x + h/6*(k1+2*k2+2*k3+k4);
    end
    thmax = max(thmax, abs(x(1))/d2r); L(:,k) = x(1:2); U(k) = u;
    if abs(x(1)) > 135*d2r, r.txt = sprintf('ARM LIMIT at %.1f s', k*Ts); return; end
    if mode == 2 && k*Ts > r.t + 5, r.ok = true; break; end
end
if r.ok, r.txt = sprintf('OK  caught at %.1f s, |th|max %.0f deg, A reached %.0f', r.t, thmax, A/d2r);
else,    r.txt = sprintf('no catch in 25 s (|th|max %.0f, A %.0f)', thmax, A/d2r); end
if doPlot
    if ~exist('figs', 'dir'), mkdir figs; end
    t = (1:k)*Ts; f = figure('Visible', 'off', 'Position', [0 0 900 650]);
    subplot(3,1,1); plot(t, (pi - abs(mod(L(2,1:k)+pi, 2*pi)-pi))/d2r); yline(165, '--');
    ylabel('from hanging [deg]'); grid on; title('Adaptive swing-up + LQR catch (\tau_c 0.025)');
    subplot(3,1,2); plot(t, L(1,1:k)/d2r); yline(135, 'r--'); yline(-135, 'r--'); ylabel('\theta [deg]'); grid on;
    subplot(3,1,3); plot(t, U(1:k)); ylabel('V'); xlabel('t [s]'); grid on;
    print(f, '-dpng', '-r110', fullfile('figs', 'swingup.png'));
end
end

