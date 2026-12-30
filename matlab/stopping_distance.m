%% stopping_distance.m
% Task 5: stopping distance and size of the safety lidar fields
%   d_arret = v t_r + v^2 / (2 a_arret)          (reaction, then braking)
%   protection field = d_arret + Z (measurement tolerance)
%   slow-down field: go from v_couloir to v_soins with an S-curve (a_max, j_max), then the protection field at v_soins
%   test 1: on the flat and down the ramp, brakes alone (worst case)
%   test 2: sensitivity to the reaction time and to the deceleration
%   test 3: one faulty brake
% Check: stop simulated step by step, compared with the formula.
% Run from the matlab folder. SI units.

clear; close all;
run('parameters.m')
[palette, ~] = report_style();
dossier_notes = 'results';
fid = fopen(fullfile(dossier_notes, 'stopping_distance.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Data (motor_sizing.m and manufacturer sheets)
t_lidar = 0.070;     % response time of the SICK nanoScan3 [s] (sheet 1100333)
t_cmd   = 0.080;     % processing, control and brake closing [s] (assumption)
t_r     = t_lidar + t_cmd;
m_eq    = 141.6;     % equivalent mass [kg] (motor_sizing.m)
M_frein = 4.0;       % torque of one BFK551 brake [N.m]
k_fr    = 0.90;      % lowest brake torque considered: -10 % (assumption; lining and environment, Kendrion manual 3.5)
% deceleration with both brakes, lowest torque (1.02 and 0.57 m/s^2 at nominal torque)
a_plat  = (2*k_fr*M_frein/r + C_rr*m*g)/m_eq;
a_desc  = (2*k_fr*M_frein/r + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
Z       = 0.10;      % tolerance added to the field [m]: 65 mm on the SICK sheet, rounded up for safety
portee  = 3.0;       % range of the nanoScan3 protection field [m]
L_robot = 0.70; l_robot = 0.70;   % size of the robot [m]

d_arret = @(v, a, tr) v.*tr + v.^2./(2*a);

%% Test 1
ecrire('--- Test 1: stopping distance (t_r = %.0f ms: lidar %.0f + control and brake %.0f) ---\n', ...
       1e3*t_r, 1e3*t_lidar, 1e3*t_cmd);
ecrire('  v [m/s]  flat [m]    downhill [m]  protection field [m]\n');
for v = [v_soins v_couloir]
    ecrire('  %6.1f  %10.2f  %12.2f  %20.2f\n', v, d_arret(v, a_plat, t_r), d_arret(v, a_desc, t_r), ...
           d_arret(v, a_desc, t_r) + Z);
end
P_soins   = d_arret(v_soins, a_desc, t_r) + Z;
P_couloir = d_arret(v_couloir, a_desc, t_r) + Z;
% slowing down from v_couloir to v_soins with the S-curve of chapter 3 (a_max, j_max):
% time dv/a_max + a_max/j_max, symmetric profile so the mean speed is (v_couloir + v_soins)/2
T_ral = (v_couloir - v_soins)/a_max + a_max/j_max;
d_ral = (v_couloir + v_soins)/2*T_ral;
R_couloir = v_couloir*t_r + d_ral + P_soins;
R_trap = v_couloir*t_r + (v_couloir^2 - v_soins^2)/(2*a_max) + P_soins;
ecrire('Slow-down field (1 -> 0.3 m/s with an S-curve, %.2f s and %.2f m, then protection): %.2f m (%.2f m without the jerk limit)\n', T_ral, d_ral, R_couloir, R_trap);
ecrire('Range of the nanoScan3 protection field: %.1f m; margin at 1 m/s: %.2f m\n', portee, portee - P_couloir);
ecrire('Stopping time: %.2f s at 1 m/s, %.2f s at 0.3 m/s (downhill)\n', t_r + v_couloir/a_desc, t_r + v_soins/a_desc);
v_lim = fzero(@(v) d_arret(v, a_desc, t_r) + Z - portee, 1.5);
ecrire('Highest speed compatible with the %.0f m range: %.2f m/s\n', portee, v_lim);

%% Test 2: sensitivity
ecrire('\n--- Test 2: protection field at 1 m/s [m] ---\n');
trs = [0.10 0.15 0.25 0.40]; as = [0.3 a_desc a_plat];
ecrire('  t_r [s] \\ a [m/s^2] %s\n', sprintf('%8.2f', as));
for tr = trs
    ecrire('  %8.2f            %s\n', tr, sprintf('%8.2f', d_arret(v_couloir, as, tr) + Z));
end

a_desc20 = (2*0.80*M_frein/r + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('Brake torque -20 %%: a = %.2f m/s^2, protection field at 1 m/s %.2f m\n', a_desc20, d_arret(v_couloir, a_desc20, t_r) + Z);

%% Test 3: one faulty brake
F_un = k_fr*M_frein/r;
a_un_plat = (F_un + C_rr*m*g)/m_eq;
a_un_desc = (F_un + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('\n--- Test 3: a single brake ---\n');
ecrire('Deceleration: %.2f m/s^2 on the flat, %.3f m/s^2 downhill\n', a_un_plat, a_un_desc);
ecrire('Stopping distance downhill: %.2f m at 1 m/s, %.2f m at 0.3 m/s\n', ...
       d_arret(v_couloir, a_un_desc, t_r), d_arret(v_soins, a_un_desc, t_r));
ecrire('Stopping distance on the flat: %.2f m at 0.3 m/s, protection field %.2f m\n', ...
       d_arret(v_soins, a_un_plat, t_r), d_arret(v_soins, a_un_plat, t_r) + Z);

%% Test 4: bumper (last resort): it triggers the stop on contact, so its crush
% stroke must cover the whole stopping distance (on the flat: the care areas have no slope)
ecrire('\n--- Test 4: crush stroke of the bumper (stop on the flat) ---\n');
for vb = [0.2 0.3 0.5 1.0]
    ecrire('  v = %.1f m/s: stroke needed %.0f mm\n', vb, 1e3*d_arret(vb, a_plat, t_r));
end
c_b = 0.10;                                      % chosen stroke [m]
v_bmax = fzero(@(v) d_arret(v, a_plat, t_r) - c_b, 0.3);
ecrire('%.0f mm stroke: the bumper is enough on its own up to %.2f m/s\n', 1e3*c_b, v_bmax);
v_bdesc = fzero(@(v) d_arret(v, a_desc, t_r) - c_b, 0.3);
ecrire('  down the ramp: up to %.2f m/s\n', v_bdesc);

%% Check: simulated stop
dt = 1e-4; x = 0; v = v_couloir; t = 0;
while v > 0
    a = (t >= t_r)*a_desc;
    x = x + v*dt - 0.5*a*dt^2*(v > a*dt);
    v = v - a*dt; t = t + dt;
end
ecrire('\n--- Check ---\nSimulated stop: %.4f m in %.3f s; formula %.4f m (difference %.1e m)\n', ...
       x, t, d_arret(v_couloir, a_desc, t_r), abs(x - d_arret(v_couloir, a_desc, t_r)));
fclose(fid);

%% Figure 50
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
vv = linspace(0, 1.6, 200);
plot(ax, vv, d_arret(vv, a_plat, t_r) + Z, 'Color', palette(2,:), 'LineWidth', 1.5, 'DisplayName', 'flat');
plot(ax, vv, d_arret(vv, a_desc, t_r) + Z, 'Color', palette(1,:), 'LineWidth', 1.5, 'DisplayName', 'downhill');
plot(ax, vv, d_arret(vv, a_un_desc, t_r) + Z, '--', 'Color', palette(5,:), 'LineWidth', 1.2, 'DisplayName', 'downhill, one brake');
yline(ax, portee, ':', 'Color', palette(9,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax, 1.58, portee + 0.22, 'range 3 m', 'FontSize', 7, 'Color', palette(9,:), 'HorizontalAlignment', 'right');
xline(ax, [v_soins v_couloir], ':', 'Color', palette(9,:), 'HandleVisibility', 'off');
xlabel(ax, 'speed [m/s]'); ylabel(ax, 'protection field [m]');
xlim(ax, [0 1.6]); ylim(ax, [0 4]);
lg = legend(ax, 'Location', 'southoutside', 'Box', 'off', 'NumColumns', 1); lg.ItemTokenSize = [14 8];
title(ax, '(a) Stopping distance and tolerance', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal');
marge = 0.15;  % sideways margin of the fields [m]: a corner of the robot sweeps 0.145 m when it turns
yc = [-1 -1 1 1]*(l_robot/2 + marge);
patch(ax, [0 R_couloir R_couloir 0] + L_robot/2, yc, palette(3,:), 'FaceAlpha', 0.20, 'EdgeColor', palette(3,:), ...
      'DisplayName', strrep(sprintf('slow-down (%.2f m)', R_couloir), '.', ','));
patch(ax, [0 P_couloir P_couloir 0] + L_robot/2, yc, palette(5,:), 'FaceAlpha', 0.35, 'EdgeColor', palette(5,:), ...
      'DisplayName', strrep(sprintf('protection at 1 m/s (%.2f m)', P_couloir), '.', ','));
patch(ax, [0 P_soins P_soins 0] + L_robot/2, yc, palette(5,:), 'FaceAlpha', 0.8, 'EdgeColor', palette(5,:), ...
      'DisplayName', strrep(sprintf('protection at 0.3 m/s (%.2f m)', P_soins), '.', ','));
patch(ax, [-1 1 1 -1]*L_robot/2, [-1 -1 1 1]*l_robot/2, palette(9,:), 'EdgeColor', 'none', 'HandleVisibility', 'off');
text(ax, 0, 0, 'robot \rightarrow', 'Color', 'w', 'FontSize', 8, 'HorizontalAlignment', 'center');
xlim(ax, [-0.5 2.8]); ylim(ax, [-0.9 0.9]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
lg = legend(ax, 'Location', 'southoutside', 'Box', 'off', 'NumColumns', 1); lg.ItemTokenSize = [14 8];
title(ax, '(b) Fields of the front lidar, seen from above', 'FontWeight', 'normal', 'FontSize', 8);
export_figure(fig, '50_stopping-distance', 12.8, 6.0);   % printed size (0.80 x 16 cm)
