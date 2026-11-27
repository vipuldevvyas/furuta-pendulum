function furuta_sketch(file, dark, C, az)
%FURUTA_SKETCH  Schematic of the rig with the angle conventions used in the model.
%   Arm along +x when theta = 0; theta drawn at 25 deg; pendulum tipped by
%   alpha toward the direction of positive arm motion. az = view azimuth.
if nargin < 4, az = 70; end
p  = furuta_params();
Lr = p.Lr; Lp = p.Lp;
th = 25*pi/180; al = 28*pi/180;
if dark
    bg = C.slate; ln = C.ondark; tx = C.white; body = [0.30 0.36 0.42];
else
    bg = [1 1 1]; ln = C.muted; tx = C.slate; body = [0.80 0.83 0.86];
end

fig = figure('Visible', 'off', 'Color', bg, 'Units', 'inches', 'Position', [0.5 0.5 4.6 4.6], 'InvertHardcopy', 'off');
ax = axes(fig, 'Position', [0.02 0.02 0.96 0.96], 'Color', bg); hold(ax, 'on'); axis(ax, 'equal', 'off');

% motor body
[xc, yc, zc] = cylinder(0.02, 40); zc = zc*0.06 - 0.06;
surf(ax, xc, yc, zc, 'FaceColor', body, 'EdgeColor', 'none');
fill3(ax, xc(2,:), yc(2,:), zc(2,:), body*0.85, 'EdgeColor', 'none');
z0 = 0.008;
plot3(ax, [0 0], [0 0], [0 z0], '-', 'Color', ln, 'LineWidth', 3);

er = [cos(th) sin(th) 0]; et = [-sin(th) cos(th) 0]; ez = [0 0 1];
tip  = Lr*er + [0 0 z0];
u    = cos(al)*ez + sin(al)*et;
pend = tip + Lp*u;

% references (theta = 0 line, upright line)
plot3(ax, [0 Lr*1.1], [0 0], [z0 z0], '--', 'Color', ln, 'LineWidth', 1);
up = tip + Lp*1.05*ez;
plot3(ax, [tip(1) up(1)], [tip(2) up(2)], [tip(3) up(3)], '--', 'Color', ln, 'LineWidth', 1);

% arm and pendulum
plot3(ax, [0 tip(1)], [0 tip(2)], [z0 tip(3)], '-', 'Color', C.copper, 'LineWidth', 8);
plot3(ax, [tip(1) pend(1)], [tip(2) pend(2)], [tip(3) pend(3)], '-', 'Color', C.teal, 'LineWidth', 6);
plot3(ax, tip(1), tip(2), tip(3), 'o', 'MarkerSize', 9, 'MarkerFaceColor', bg, 'MarkerEdgeColor', ln, 'LineWidth', 1.5);
plot3(ax, pend(1), pend(2), pend(3), 'o', 'MarkerSize', 7, 'MarkerFaceColor', C.teal, 'MarkerEdgeColor', C.teal);

% angle arcs
a = linspace(0, th, 30); rr = 0.045;
plot3(ax, rr*cos(a), rr*sin(a), z0*ones(size(a)), '-', 'Color', tx, 'LineWidth', 1.8);
b = linspace(0, al, 30); ra = 0.07;
arc = tip + ra*(cos(b)'*ez + sin(b)'*et);
plot3(ax, arc(:,1), arc(:,2), arc(:,3), '-', 'Color', tx, 'LineWidth', 1.8);

fs = 22;
lt = 0.062*[cos(th/2) sin(th/2) 0] + [0 0 z0 + 0.006];
text(ax, lt(1), lt(2), lt(3), '\theta', 'Color', tx, 'FontSize', fs, 'FontName', 'Cambria');
la = tip + 0.088*(cos(al/2)*ez + sin(al/2)*et);
text(ax, la(1), la(2), la(3), '\alpha', 'Color', tx, 'FontSize', fs, 'FontName', 'Cambria');
mid = 0.5*tip + [0 0 -0.016];
text(ax, mid(1), mid(2), mid(3), 'L_r', 'Color', C.copper, 'FontSize', 16, 'FontName', 'Calibri', 'FontWeight', 'bold');
mp = tip + 0.55*Lp*u + 0.02*et;
text(ax, mp(1), mp(2), mp(3), 'L_p', 'Color', C.teal, 'FontSize', 16, 'FontName', 'Calibri', 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
text(ax, 0, 0, -0.072, 'gearmotor', 'Color', ln, 'FontSize', 12, 'FontName', 'Calibri', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top');

view(ax, az, 18);
set(fig, 'PaperUnits', 'inches', 'PaperPosition', [0 0 4.6 4.6], 'PaperSize', [4.6 4.6]);
print(fig, file, '-dpng', '-r200');
close(fig);
end

