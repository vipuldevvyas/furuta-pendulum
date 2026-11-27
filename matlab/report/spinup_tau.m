function R = spinup_tau(file, tags)
%SPINUP_TAU  Mechanical time constant from every run start in a DAQ log.
%   A step in voltage from rest gives  w(t) = w_ss (1 - exp(-(t-t0)/tau))
%   and angle  th(t) = w_ss [ (t-t0) - tau (1 - exp(-(t-t0)/tau)) ].
%   The angle (unwrapped counts) is fitted over the first 0.6 s of each run,
%   which is much less noisy than the 20 ms velocity column.
%   R: struct array with fields tau [s], w_ss [rad/s], t0 [s], rmse [rad], duty.
if nargin < 2, tags = {'FORWARD', 'REVERSE'}; end
lines = splitlines(fileread(file));
nc = cellfun(@(s) sum(s == ','), lines);
isd = ~cellfun(@isempty, regexp(lines, '^-?\d+,', 'once')) & nc == 5;
d = reshape(sscanf(strjoin(lines(isd), ','), '%f,'), 6, []).';
cum = cumsum(isd);
R = struct('tau', {}, 'w_ss', {}, 'gt0', {}, 'rmse', {}, 'duty', {}, 't', {}, 'th', {});
for i = find(startsWith(lines, '#') & contains(lines, tags)).'
    r0 = cum(i) + 1;
    % stop at the first comment after the start (STOPPED, I2C LOST ...)
    nxt = find(startsWith(lines((i+1):end), '#'), 1);
    if isempty(nxt), r1 = size(d,1); else, r1 = cum(i + nxt); end
    if r1 - r0 < 70, continue; end
    rows = r0:min(r1, r0 + 60);                      % first 0.6 s
    t  = (d(rows,2) - d(r0,2))/1000;
    th = (d(rows,4) - d(r0,4))*2*pi/4096;
    if abs(th(end)) < 3, continue; end
    sg = sign(th(end)); th = sg*th;
    wl = polyfit(t(t > 0.35), th(t > 0.35), 1); wss0 = wl(1);
    model = @(q, t) q(2)*max(t - q(3), 0) - q(2)*q(1)*(1 - exp(-max(t - q(3), 0)/q(1)));
    cost  = @(q) sum((model(q, t) - th).^2) + 1e6*(q(1) <= 0.002) + 1e6*(abs(q(3)) > 0.05);
    q = fminsearch(cost, [0.03 wss0 0.0], optimset('TolX', 1e-6, 'TolFun', 1e-10, 'MaxFunEvals', 4000));
    R(end+1) = struct('tau', q(1), 'w_ss', q(2), 'gt0', q(3), ...
                      'rmse', sqrt(mean((model(q,t) - th).^2)), 'duty', abs(d(r0,6))/10, ...
                      't', t, 'th', th); %#ok<AGROW>
end
end
