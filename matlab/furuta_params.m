function p = furuta_params()
%FURUTA_PARAMS  Physical parameters of the Furuta pendulum, SI units.
%
%   Geometry : user's measurements + SolidWorks, 2026-11-25
%   Motor    : bench tests A/C/D, 2026-11-24 (output-shaft referred, N = 1)
%
%   Coordinates (used everywhere in this folder):
%     theta : arm angle about the vertical motor axis
%     alpha : pendulum angle, 0 = UPRIGHT, positive = tipped in the
%             direction of positive arm motion
%     state x = [theta; alpha; theta_dot; alpha_dot],  input u = motor volts

p.g = 9.81;

% ---------------- Rotary arm -------------------------------------------
p.Lr     = 0.0785;      % motor axis -> pendulum pivot                [m]
p.mr     = 0.0457;      % upper part 30 g + axle 15.7 g (info only)   [kg]
p.Jr_arm = 5.247e-5;    % 201.86 + 322.84 g*cm^2 about motor axis    [kg m^2]
p.Jm     = 0.81e-4;     % gearmotor as one black box (built-in gears + shaft),
                        % at its output shaft. Spin-up time constant 39 ms
                        % (two clean 100 % runs) gives 0.81e-4; coast-down
                        % 0.6..1.8e-4. No gear ratio anywhere (N = 1).
p.Jr     = p.Jr_arm + p.Jm;   % all arm-side inertia except the pendulum

% ---------------- Pendulum (6 mm rod, pivot at one end) ----------------
p.mp    = 0.027;        % [kg]
p.Lp    = 0.135;        % [m]
p.lp    = p.Lp/2;       % pivot -> CoM [m] (assumes pivot exactly at rod end)
p.rp    = 0.003;        % rod radius [m]
p.Jp_cm = p.mp*(p.Lp^2/12 + p.rp^2/4);  % about CoM, perpendicular to rod
p.Jp_ax = p.mp*p.rp^2/2;                % about the rod's own long axis
p.Jp    = p.Jp_cm + p.mp*p.lp^2;        % about the pivot (= 1.64e-4)
p.bp    = 1.0e-5;       % pivot viscous damping [N m s/rad] PLACEHOLDER,
                        % fit from the free-swing log

% ---------------- Motor + friction (output shaft) ----------------------
p.R     = 17.5;         % [ohm]
p.Kt    = 0.127;        % [N m/A]  torque test, all 19 points 0-1117 g
p.I0    = 0.049;        % [A] no-load current, torque-test intercept
                        % max torque = Kt*(V/R - I0)  (line at stall current V/R)
p.Ke    = 0.281;        % [V s/rad]  Test C fit
p.br    = 2.0e-5;       % viscous [N m s/rad]  Test C, 30-100 % points
p.tau_c = 0.0111;       % kinetic Coulomb [N m]
p.tau_s = 0.0121;       % breakaway (static) [N m]
p.Vsup  = 12;           % supply [V]  (duty_pm = V/Vsup*1000)

% ---------------- Sensors / timing (firmware v2.5) ---------------------
p.Ts      = 1e-3;              % control / sample period [s]
p.cpr     = 4096;              % AS5600 counts per rev
p.q       = 2*pi/p.cpr;        % angle quantum [rad]
p.vel_win = 20;                % firmware velocity window [samples]
end
