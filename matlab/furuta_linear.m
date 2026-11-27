function [A, B] = furuta_linear(p)
%FURUTA_LINEAR  Linearisation about the upright equilibrium (alpha = 0).
%   x_dot = A x + B V,  x = [theta; alpha; theta_dot; alpha_dot].
%   Coulomb friction is left out (non-smooth); the sim adds it back.

mLl = p.mp*p.Lr*p.lp;
M0  = [p.Jr + p.mp*p.Lr^2 + p.Jp_ax, mLl;
       mLl,                          p.Jp];

d_r = p.Kt*p.Ke/p.R + p.br;          % back-EMF + viscous damping on arm

% M0 * [th_dd; al_dd] = K0 * x + G0 * V
K0 = [0,               0, -d_r,  0;
      0, p.mp*p.g*p.lp,    0, -p.bp];
G0 = [p.Kt/p.R; 0];

A = [zeros(2), eye(2); M0\K0];
B = [0; 0; M0\G0];
end
