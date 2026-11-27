function r = run_balance(pp, K, x0, o)
%RUN_BALANCE  One closed-loop run of the discrete LQR on the nonlinear model.
%   pp : plant parameters (may differ from the design ones)
%   K  : 1x4 gain, u = -K*x
%   x0 : initial state [theta; alpha; theta_dot; alpha_dot]
%   o  : options  tf, nsub, friction, quant, W (velocity window, samples),
%                 ff (Coulomb feed-forward), ideal (controller sees exact state)

N = round(o.tf/pp.Ts); h = pp.Ts/o.nsub;
x = x0;
qz = @(a) o.quant*round(a/pp.q)*pp.q + (~o.quant)*a;
th_hist = repmat(qz(x(1)), o.W+1, 1);  al_hist = repmat(qz(x(2)), o.W+1, 1);
r.t = (0:N-1)*pp.Ts; r.x = zeros(4,N); r.u = zeros(1,N); r.ok = true; r.fail = '';
Vc = pp.tau_c*pp.R/pp.Kt;
for k = 1:N
    th_m = qz(x(1)); al_m = qz(x(2));
    th_hist = [th_hist(2:end); th_m];  al_hist = [al_hist(2:end); al_m];
    if o.ideal
        xm = x;
    else
        xm = [th_m; al_m; (th_hist(end)-th_hist(1))/(o.W*pp.Ts); ...
                          (al_hist(end)-al_hist(1))/(o.W*pp.Ts)];
    end
    u = -K*xm;
    if o.ff, u = u + Vc*sign(u); end
    u = max(-pp.Vsup, min(pp.Vsup, u));
    r.x(:,k) = x; r.u(k) = u;
    for s = 1:o.nsub                                   % RK4, ZOH input
        k1 = furuta_dynamics(x,        u, pp, o.friction);
        k2 = furuta_dynamics(x+h/2*k1, u, pp, o.friction);
        k3 = furuta_dynamics(x+h/2*k2, u, pp, o.friction);
        k4 = furuta_dynamics(x+h*k3,   u, pp, o.friction);
        x = x + h/6*(k1+2*k2+2*k3+k4);
    end
    if abs(x(2)) > 80*pi/180, r.ok = false; r.fail = 'pendulum fell'; break; end
    if abs(x(1)) > pi,        r.ok = false; r.fail = 'arm hit +/-180 deg limit'; break; end
end
r.t = r.t(1:k); r.x = r.x(:,1:k); r.u = r.u(1:k);
last = r.t > r.t(end) - 2;
r.al_rms = rms(r.x(2,last))*180/pi;
r.th_pp  = (max(r.x(1,last)) - min(r.x(1,last)))*180/pi;
r.umax   = max(abs(r.u));
end
