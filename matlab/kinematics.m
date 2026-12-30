%% kinematics.m
% Task 2 (part 1): kinematic model of the differential drive robot
% - forward model: (wd, wg) -> (v, w)     wd: right wheel, wg: left wheel
% - inverse model: (v, w)   -> (wd, wg)
% - non-holonomic constraint
% - check: simulated path compared with the analytical solution (circle)
% Biomedical robotics course, Pr. El Hansali, 2026-2027 - O. Nasslahsen
%
% Run from the matlab folder. SI units, angles in radians.

clear; close all; clc;
run('parameters.m')
addpath('style');   % um6ss_style, um6ss_commas
% Palette: arc = order of the spectrum (blue,
% teal, green, yellow, orange, coral, violet); palette = order of the roles
% (blue, green, orange, violet, coral, teal, mauve, taupe, grey, yellow).
arc = [0.227 0.435 0.753; 0.176 0.690 0.710; 0.302 0.682 0.431; 0.949 0.710 0.188;
       0.949 0.529 0.231; 0.902 0.361 0.353; 0.525 0.408 0.761];
palette = [arc([1 3 5 7 6 2],:); 0.690 0.482 0.596; 0.561 0.482 0.416; 0.506 0.522 0.533; arc(4,:)];
arc_n = @(n) arc(round(linspace(1, size(arc,1), n)),:);   % n colours spread over the spectrum
police = 'Times New Roman';                        % the installed serif font closest to Latin Modern
for cand = {'Latin Modern Roman', 'LM Roman 10', 'CMU Serif', 'Cambria'}
    if any(strcmpi(listfonts, cand{1})), police = cand{1}; break; end
end
set(groot, 'defaultAxesColorOrder', palette, 'defaultAxesFontName', police, 'defaultTextFontName', police);

dossier_fig   = fullfile('..', 'figures');
dossier_notes = 'results';
if ~exist(dossier_fig, 'dir');   mkdir(dossier_fig);   end
if ~exist(dossier_notes, 'dir'); mkdir(dossier_notes); end

%% 1. Matrices of the forward and inverse models
% v = r/2 (wd + wg)      w = r/b (wd - wg)
J_dir = [ r/2,  r/2 ;
          r/b, -r/b ];
J_inv_analytique = [ 1/r,  b/(2*r) ;
                     1/r, -b/(2*r) ];

err_inverse  = norm(inv(J_dir) - J_inv_analytique);
err_identity = norm(J_dir*J_inv_analytique - eye(2));
fprintf('--- Forward and inverse models ---\n');
fprintf('det(J_dir) = %.4e (non-zero: the model can be inverted)\n', det(J_dir));
fprintf('||inv(J_dir) - J_inv analytique|| = %.2e\n', err_inverse);
fprintf('||J_dir * J_inv - I||               = %.2e\n', err_identity);

%% 2. Wheel speeds at the operating points of the assignment
cas = { 'Corridor, straight',   v_couloir, 0 ;
        'Care area, straight',   v_soins,   0 ;
        'Turn on the spot',      0,         0.5 ;
        'Turn R = 2 m, corridor', v_couloir, v_couloir/2 };
fprintf('\n--- Wheel speeds (inverse model) ---\n');
fprintf('%-26s %6s %7s %9s %9s %9s\n', 'Case', 'v', 'w', 'wd', 'wg', 'Nd');
fprintf('%-26s %6s %7s %9s %9s %9s\n', '', '[m/s]', '[rad/s]', '[rad/s]', '[rad/s]', '[tr/min]');
tab_cas = zeros(size(cas,1), 4);
for k = 1:size(cas,1)
    q = J_inv_analytique*[cas{k,2}; cas{k,3}];
    tab_cas(k,:) = [cas{k,2}, cas{k,3}, q(1), q(2)];
    fprintf('%-26s %6.2f %7.2f %9.3f %9.3f %9.1f\n', cas{k,1}, cas{k,2}, cas{k,3}, q(1), q(2), q(1)*60/(2*pi));
end
w_roue_max = v_couloir/r;           % wheel speed in a straight line at 1 m/s
fprintf('Wheel speed at v_couloir: %.2f rad/s = %.1f rpm (input for T4)\n', ...
        w_roue_max, w_roue_max*60/(2*pi));

%% 3. Check: constant wheel speeds -> arc of a circle
% Analytical solution: radius R = v/w = (b/2)(wd+wg)/(wd-wg), centre (0, R)
wd = 12; wg = 10;                   % [rad/s], test case
q  = J_dir*[wd; wg];  v = q(1); w = q(2);
R_analytique = v/w;
dt = 0.01; T = 2*pi/abs(w);         % one full turn
[t, X] = simuler_roues(@(t) [wd; wg], [0;0;0], T, dt, r, r, b);

dist_centre = hypot(X(1,:), X(2,:) - R_analytique);
err_cercle  = abs(dist_centre - R_analytique);
fprintf('\n--- Analytical check against simulation (wd = %g, wg = %g rad/s) ---\n', wd, wg);
fprintf('v = %.4f m/s, w = %.4f rad/s, R analytique = %.4f m\n', v, w, R_analytique);
fprintf('Largest distance to the analytical circle over one turn: %.2e m\n', max(err_cercle));

% Same test with an explicit Euler integration, to show the effect of the scheme
X_e = zeros(3, numel(t));
for k = 1:numel(t)-1
    X_e(:,k+1) = X_e(:,k) + dt*[v*cos(X_e(3,k)); v*sin(X_e(3,k)); w];
end
err_euler = abs(hypot(X_e(1,:), X_e(2,:) - R_analytique) - R_analytique);
fprintf('Same test, explicit Euler dt = %.2f s: largest distance = %.2e m\n', dt, max(err_euler));

%% 4. Non-holonomic constraint: no sideways speed
% -xdot sin(theta) + ydot cos(theta) = 0
xdot = gradient(X(1,:), dt); ydot = gradient(X(2,:), dt);
v_lat = -xdot.*sin(X(3,:)) + ydot.*cos(X(3,:));
v_lon =  xdot.*cos(X(3,:)) + ydot.*sin(X(3,:));
fprintf('\n--- Non-holonomic constraint ---\n');
fprintf('max |sideways speed| = %.2e m/s, mean forward speed = %.4f m/s\n', ...
        max(abs(v_lat(2:end-1))), mean(v_lon(2:end-1)));

%% 5. Figure: three typical motions with the heading of the robot
fig = figure('Color','w');
tiledlayout(fig, 1, 2, 'TileSpacing','compact', 'Padding','compact');

ax = nexttile; um6ss_style(ax); hold on; axis equal;
mouvements = { [10;10],  '\omega_d = \omega_g = 10 rad/s' ;
               [12;10],  '\omega_d = 12, \omega_g = 10 rad/s' ;
               [ 4;-4],  '\omega_d = -\omega_g = 4 rad/s' };
couleurs = get(groot, 'defaultAxesColorOrder');
for k = 1:3
    [~, Xk] = simuler_roues(@(t) mouvements{k,1}, [0;0;0], 3, dt, r, r, b);
    plot(Xk(1,:), Xk(2,:), '-', 'Color', couleurs(k,:), 'LineWidth', 1.5, ...
         'DisplayName', mouvements{k,2});
    idx = round(linspace(1, size(Xk,2), 6));
    quiver(Xk(1,idx), Xk(2,idx), 0.3*cos(Xk(3,idx)), 0.3*sin(Xk(3,idx)), 0, ...
           'Color', couleurs(k,:), 'LineWidth', 1, 'MaxHeadSize', 0.8, 'HandleVisibility','off');
end
xlabel('x [m]'); ylabel('y [m]');
title('(a) Constant wheel speeds for 3 s', 'FontWeight','normal', 'FontSize', 9);
legend('Location','southoutside', 'Box', 'off');

ax = nexttile; um6ss_style(ax); hold on;
plot(t, v_lon, 'Color', couleurs(1,:), 'LineWidth', 1.4, 'DisplayName', 'forward speed');
plot(t, v_lat, 'Color', couleurs(3,:), 'LineWidth', 1.4, 'DisplayName', 'sideways speed');
xlabel('t [s]'); ylabel('speed [m/s]');
title('(b) Arc \omega_d = 12, \omega_g = 10 rad/s', 'FontWeight','normal', 'FontSize', 9);
legend('Location','east', 'Box', 'off'); ylim([-0.2 1.0]); yticks(-0.2:0.2:1.0);

set(fig, 'Units', 'centimeters'); fig.Position(3:4) = [16 7.5];
for a = findobj(fig, 'Type', 'axes')', um6ss_commas(a); end
for lg = findobj(fig, 'Type', 'legend')', lg.String = strrep(lg.String, '.', ','); lg.FontName = police; end
exportgraphics(fig, fullfile('..', 'figures', '22_kinematics-motions.pdf'), ...
               'ContentType', 'vector', 'BackgroundColor', 'white');

%% 6. Results for the report
fid = fopen(fullfile(dossier_notes, 'kinematics.txt'), 'w');
fprintf(fid, 'det_J_dir = %.6e\n', det(J_dir));
fprintf(fid, 'err_identity = %.3e\n', err_identity);
for k = 1:size(cas,1)
    fprintf(fid, 'case %-26s v=%.2f w=%.2f wd=%.3f wg=%.3f rad/s\n', cas{k,1}, tab_cas(k,:));
end
fprintf(fid, 'w_roue_couloir = %.4f rad/s (%.2f tr/min)\n', w_roue_max, w_roue_max*60/(2*pi));
fprintf(fid, 'test wd=%g wg=%g rad/s ; v = %.4f m/s ; w = %.4f rad/s ; R = %.4f m\n', wd, wg, v, w, R_analytique);
fprintf(fid, 'err_circle_max_exact = %.3e m\n', max(err_cercle));
fprintf(fid, 'err_circle_max_euler = %.3e m\n', max(err_euler));
fprintf(fid, 'v_lat_max = %.3e m/s\n', max(abs(v_lat(2:end-1))));
fclose(fid);
fprintf('\nFigure and results written.\n');

%% Local functions
function [t, X] = simuler_roues(f_roues, X0, T, dt, r_d, r_g, b)
% Integrates the kinematic model over [0, T]. f_roues(t) returns [wd; wg].
% r_d, r_g: real radii of the right and left wheels (equal except in the drift study).
% Exact integration of the arc over each step (constant speeds over dt).
    t = 0:dt:T; N = numel(t);
    X = zeros(3, N); X(:,1) = X0;
    for k = 1:N-1
        q  = f_roues(t(k));
        v  = (r_d*q(1) + r_g*q(2))/2;
        w  = (r_d*q(1) - r_g*q(2))/b;
        X(:,k+1) = pas_unicycle(X(:,k), v, w, dt);
    end
end

function Xn = pas_unicycle(X, v, w, dt)
% One exact integration step of the unicycle model (arc or straight segment)
    th = X(3);
    if abs(w) < 1e-9
        Xn = X + [v*dt*cos(th); v*dt*sin(th); 0];
    else
        Xn = X + [ v/w*(sin(th + w*dt) - sin(th));
                  -v/w*(cos(th + w*dt) - cos(th));
                   w*dt ];
    end
end

function virgules(fig)
% Decimal comma on the tick labels and in the legends (French convention)
    drawnow;
    for ax = findall(fig, 'Type', 'axes')'
        ax.XTickLabel = strrep(ax.XTickLabel, '.', ',');
        ax.YTickLabel = strrep(ax.YTickLabel, '.', ',');
    end
    for lg = findall(fig, 'Type', 'legend')'
        lg.String = strrep(lg.String, '.', ',');
    end
end
