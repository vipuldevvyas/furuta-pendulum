%DERIVE_EOM_CHECK  Independent symbolic derivation of the Furuta EOM
% (rotation matrices + rigid-body kinetic energy + Lagrange), compared
% numerically against furuta_dynamics.m and furuta_linear.m.

clear; p = furuta_params();

syms th al thd ald thdd aldd V real
syms Jr mp Lr lp Jcm Jax g Kt Ke R br bp real

Rz = [cos(th) -sin(th) 0; sin(th) cos(th) 0; 0 0 1];
% Pendulum frame: rotate about the arm (local x) by -alpha so that
% positive alpha tips the rod toward +y of the arm frame (direction of
% positive arm motion). Rod lies along the pendulum frame's z axis.
Rx = @(a) [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
Rp = Rz*Rx(-al);

q   = [th; al];   qd = [thd; ald];   qdd = [thdd; aldd];
ddt = @(e) jacobian(e, q)*qd + jacobian(e, qd)*qdd;   % total time derivative

% CoM position and velocity
r_cm = Rz*[Lr; 0; 0] + Rp*[0; 0; lp];
v_cm = jacobian(r_cm, q)*qd;

% Body angular velocity from skew(Rp' * Rp_dot)
Rp_dot = reshape(jacobian(Rp(:), q)*qd, 3, 3);
W = simplify(Rp.'*Rp_dot);
w_b = [W(3,2); W(1,3); W(2,1)];
I_b = diag([Jcm, Jcm, Jax]);

T = 1/2*Jr*thd^2 + 1/2*mp*(v_cm.'*v_cm) + 1/2*w_b.'*I_b*w_b;
U = mp*g*r_cm(3);
L = simplify(T - U);

Qgen = [Kt/R*(V - Ke*thd) - br*thd; -bp*ald];      % generalised forces
EOM  = simplify(ddt(jacobian(L, qd).') - jacobian(L, q).' - Qgen);

sol = solve(EOM == 0, [thdd, aldd]);
acc = simplify([sol.thdd; sol.aldd]);

% ---------- numerical comparison against furuta_dynamics ----------------
vals = {Jr, p.Jr; mp, p.mp; Lr, p.Lr; lp, p.lp; Jcm, p.Jp_cm; Jax, p.Jp_ax;
        g, p.g; Kt, p.Kt; Ke, p.Ke; R, p.R; br, p.br; bp, p.bp};
acc_n = subs(acc, vals(:,1), vals(:,2));
f_sym = matlabFunction(acc_n, 'Vars', {th, al, thd, ald, V});

rng(1); worst = 0;
for k = 1:200
    x  = [randn; (rand*2-1)*pi; 5*randn; 10*randn];
    u  = 12*(rand*2-1);
    a1 = f_sym(x(1), x(2), x(3), x(4), u);
    dx = furuta_dynamics(x, u, p, false);
    worst = max(worst, norm(a1 - dx(3:4))/max(1, norm(a1)));
end
fprintf('EOM check: worst relative error over 200 random states = %.2e\n', worst);
assert(worst < 1e-9, 'furuta_dynamics disagrees with symbolic derivation');

% ---------- linearisation check ----------------------------------------
[A, B] = furuta_linear(p);
h = 1e-6; An = zeros(4); x0 = zeros(4,1);
for i = 1:4
    e = zeros(4,1); e(i) = h;
    An(:,i) = (furuta_dynamics(x0+e,0,p,false) - furuta_dynamics(x0-e,0,p,false))/(2*h);
end
Bn = (furuta_dynamics(x0,h,p,false) - furuta_dynamics(x0,-h,p,false))/(2*h);
fprintf('Linearisation check: |A-An| = %.2e, |B-Bn| = %.2e\n', ...
        norm(A-An)/norm(A), norm(B-Bn)/norm(B));
