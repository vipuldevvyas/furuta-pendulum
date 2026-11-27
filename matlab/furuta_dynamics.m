function dx = furuta_dynamics(x, V, p, use_friction)
%FURUTA_DYNAMICS  Nonlinear Furuta pendulum + DC gearmotor.
%   dx = furuta_dynamics(x, V, p)            includes Coulomb friction
%   dx = furuta_dynamics(x, V, p, false)     viscous only
%
%   x = [theta; alpha; theta_dot; alpha_dot], alpha = 0 upright.
%   Equations derived by Lagrange (rigid pendulum with CoM and inertia
%   tensor); cross-checked against derive_eom_check.m.

if nargin < 4, use_friction = true; end

th_d = x(3);  al = x(2);  al_d = x(4);
s = sin(al);  c = cos(al);

mLl = p.mp*p.Lr*p.lp;
dJ  = p.Jp - p.Jp_ax;

% Mass matrix
M11 = p.Jr + p.mp*p.Lr^2 + p.Jp*s^2 + p.Jp_ax*c^2;
M12 = mLl*c;
M22 = p.Jp;

% Motor torque at the output shaft
tau_m = p.Kt/p.R*(V - p.Ke*th_d);

% Arm friction (Coulomb smoothed with tanh, 0.01 rad/s scale)
tau_f = p.br*th_d;
if use_friction
    tau_f = tau_f + p.tau_c*tanh(th_d/0.01);
end

f1 = tau_m - tau_f - 2*dJ*s*c*th_d*al_d + mLl*s*al_d^2;
f2 = dJ*s*c*th_d^2 + p.mp*p.g*p.lp*s - p.bp*al_d;

det = M11*M22 - M12^2;
th_dd = ( M22*f1 - M12*f2)/det;
al_dd = (-M12*f1 + M11*f2)/det;

dx = [th_d; al_d; th_dd; al_dd];
end
