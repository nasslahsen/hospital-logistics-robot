%% suspension.m
% Task 3 (part 2): suspension of the tray holder (1 DOF mass-spring-damper)
% Vertical excitation of the chassis: the driving wheel (radius r) climbs a step
% of height h at speed v. The wheel centre rises over the length
% l = sqrt(2 r h - h^2); the rise is modelled as a half sine
% z0 = h/2 (1 - cos(pi x / l)) (rigid chassis, rigid wheel).
%   test 1: 5 mm step at 1 m/s, fixed tray against suspended tray
%   test 2: effect of the step height, of the speed and of zeta
%   test 3: high step, the available travel is exceeded (limit of the linear model)
% Check: simulated transmissibility compared with the analytical formula.
% Run from the matlab folder. SI units.

clear; close all;
run('parameters.m')
[palette, arc_n] = report_style();
dossier_notes = 'results';
fid = fopen(fullfile(dossier_notes, 'suspension.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Assumptions
m_s    = 10;        % suspended mass: one full sample tray [kg] (assumption)
course = 0.010;     % travel available in the drawer, +/- [m] (assumption)
h_nom  = 0.005;     % nominal step: level difference at a lift threshold, +/- 5 mm (KONE TranSys)
v_nom  = v_couloir; % crossing at maximum speed (worst case)
dt     = 1e-4;      % simulation step [s]

fleche_max = 0.020; % static sag allowed under the weight of the tray (spring without preload) [m] (assumption)
T_lim      = 2;     % amplification allowed at resonance [-] (assumption)
h_max      = 0.010; % highest step to absorb without hitting the end stop [m]

%% Choice of f_n and zeta on a grid
% Goal: lowest peak acceleration on the nominal step, with
%   - travel <= course on the h_max step at v_nom,
%   - static sag g/w_n^2 <= fleche_max (so f_n >= f_min),
%   - peak of the transmissibility <= T_lim.
T_th  = @(rr, z) sqrt((1 + (2*z*rr).^2)./((1 - rr.^2).^2 + (2*z*rr).^2));
f_grille = 1:0.25:8;  z_grille = 0.10:0.05:1.0;
A_pic = nan(numel(z_grille), numel(f_grille)); X_pic = A_pic;
for i = 1:numel(z_grille)
    for k = 1:numel(f_grille)
        [~, ~, ~, acc] = reponse_marche(f_grille(k), z_grille(i), h_nom, v_nom, r, dt);
        [~, ~, ~, ~, rel] = reponse_marche(f_grille(k), z_grille(i), h_max, v_nom, r, dt);
        A_pic(i,k) = max(abs(acc)); X_pic(i,k) = max(abs(rel));
    end
end
f_min = sqrt(g/fleche_max)/(2*pi);
T_max = arrayfun(@(z) max(T_th(logspace(-1, 1, 2000), z)), z_grille)';
A_ok = A_pic;
A_ok(X_pic > stroke | f_grille < f_min | T_max > T_lim) = Inf;
[~, idx] = min(A_ok(:)); [i0, k0] = ind2sub(size(A_ok), idx);
f_n = f_grille(k0); zeta = z_grille(i0);
w_n = 2*pi*f_n; k_s = m_s*w_n^2; c_s = 2*zeta*m_s*w_n;
ecrire('--- Choice (grid f_n %.2f to %.2f Hz, zeta %.2f to %.2f) ---\n', f_grille(1), f_grille(end), z_grille(1), z_grille(end));
ecrire('Criterion: lowest peak acceleration on the nominal step, with travel <= %.0f mm on %.0f mm,\n', 1e3*course, 1e3*h_max);
ecrire('          static sag <= %.0f mm (f_n >= %.2f Hz), amplification <= %.1f\n', 1e3*fleche_max, f_min, T_lim);
ecrire('Without these last two constraints, the optimum would be at the softest corner of the grid (%.2f Hz, zeta %.2f)\n', ...
       f_grille(1), z_grille(1));
ecrire('Amplification at resonance for the chosen zeta: %.2f\n', T_max(i0));
ecrire('Chosen: f_n = %.2f Hz, zeta = %.2f -> k = %.0f N/m, c = %.1f N.s/m (m_s = %.0f kg)\n', f_n, zeta, k_s, c_s, m_s);
ecrire('Static sag without preload: %.1f mm\n', 1e3*m_s*g/k_s);

%% Test 1: nominal
[t, z0, a0, acc, rel, l] = reponse_marche(f_n, zeta, h_nom, v_nom, r, dt);
a0_th = h_nom/2*(pi*v_nom/l)^2;               % analytical peak of the half sine
ecrire('\n--- Test 1: %.0f mm step at %.1f m/s ---\n', 1e3*h_nom, v_nom);
ecrire('Rise length l = %.1f mm, time %.1f ms\n', 1e3*l, 1e3*l/v_nom);
ecrire('Fixed tray:     peak %.2f m/s^2 (analytical %.2f m/s^2, difference %.2f %%)\n', ...
       max(abs(a0)), a0_th, 100*(max(abs(a0))/a0_th - 1));
ecrire('Suspended tray: peak %.3f m/s^2, max travel %.2f mm; reduction x%.0f\n', ...
       max(abs(acc)), 1e3*max(abs(rel)), max(abs(a0))/max(abs(acc)));
joint = 0.005;                                 % floor tile joint 5 mm wide (assumption)
ecrire('Tile joint of %.0f mm: the %.0f mm wheel only drops by %.3f mm\n', ...
       1e3*joint, 2e3*r, 1e3*(r - sqrt(r^2 - (joint/2)^2)));

%% Test 2: variations
ecrire('\n--- Test 2: step height and speed (f_n = %.2f Hz, zeta = %.2f) ---\n', f_n, zeta);
ecrire('  h [mm]  v [m/s]  peak, fixed [m/s^2]  peak, suspended [m/s^2]  travel [mm]\n');
for h = [0.002 0.005 0.010]
    for v = [v_soins v_couloir]
        [~, ~, a0k, ak, rk] = reponse_marche(f_n, zeta, h, v, r, dt);
        ecrire('  %6.0f  %7.1f  %16.2f  %20.3f  %16.2f\n', 1e3*h, v, max(abs(a0k)), max(abs(ak)), 1e3*max(abs(rk)));
    end
end
ecrire('Effect of zeta (f_n = %.2f Hz, nominal step):\n', f_n);
for z = unique(round([0.1 0.3 zeta 0.7 1.0], 2))
    [~, ~, ~, ak, rk] = reponse_marche(f_n, z, h_nom, v_nom, r, dt);
    ecrire('  zeta = %.2f: peak %.3f m/s^2, travel %.2f mm\n', z, max(abs(ak)), 1e3*max(abs(rk)));
end

%% Check: simulated / analytical transmissibility
f_test = [0.5 1 1.5 2 3 4 6 8 12];
T_sim = zeros(size(f_test));
for k = 1:numel(f_test)
    T_sim(k) = transmissibilite(f_test(k), f_n, zeta, dt);
end
err = abs(T_sim - T_th(f_test/f_n, zeta))./T_th(f_test/f_n, zeta);
ecrire('\n--- Check: transmissibility in steady harmonic motion ---\n');
ecrire('  f [Hz]: %s\n', sprintf('%7.2f', f_test));
ecrire('  simul.: %s\n', sprintf('%7.3f', T_sim));
ecrire('  theor.: %s\n', sprintf('%7.3f', T_th(f_test/f_n, zeta)));
ecrire('Largest relative difference: %.2e\n', max(err));
ecrire('Cut-off frequency (T = 1): %.2f Hz\n', sqrt(2)*f_n);

%% Test 3: high step (limit case)
h3 = 0.020;
[~, ~, a03, a3, r3] = reponse_marche(f_n, zeta, h3, v_nom, r, dt);
ecrire('\n--- Test 3: %.0f mm step at %.1f m/s ---\n', 1e3*h3, v_nom);
ecrire('Fixed peak %.1f m/s^2, suspended peak %.2f m/s^2, travel %.1f mm > stroke %.0f mm : end stop reached\n', ...
       max(abs(a03)), max(abs(a3)), 1e3*max(abs(r3)), 1e3*course);

%% Test 4: mass of the tray (same spring and damper)
ecrire('\n--- Test 4: mass of the tray (k = %.0f N/m, c = %.1f N.s/m), %.0f mm step at %.1f m/s ---\n', k_s, c_s, 1e3*h_nom, v_nom);
ecrire('  m [kg]  f_n [Hz]  zeta  sag [mm]  peak [m/s^2]  travel [mm]\n');
for mk = [2 5 10 15 20]
    fk = sqrt(k_s/mk)/(2*pi); zk = c_s/(2*sqrt(k_s*mk));
    [~, ~, ~, ak, rk] = reponse_marche(fk, zk, h_nom, v_nom, r, dt);
    ecrire('  %6.0f  %8.2f  %4.2f  %11.1f  %11.2f  %16.2f\n', mk, fk, zk, 1e3*mk*g/k_s, max(abs(ak)), 1e3*max(abs(rk)));
end
fclose(fid);

%% Figure: response to the nominal step, and transmissibility
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, 1e3*t, a0, 'Color', palette(9,:), 'LineWidth', 1.1, 'DisplayName', 'fixed tray');
plot(ax, 1e3*t, acc, 'Color', palette(1,:), 'LineWidth', 1.6, 'DisplayName', 'suspended tray');
set(ax, 'YScale', 'linear'); xlim(ax, [0 400]);
xlabel(ax, 't [ms]'); ylabel(ax, 'a_z [m/s^2]');
title(ax, sprintf('(a) Step of %.0f mm at %.0f m/s', 1e3*h_nom, v_nom), 'FontWeight', 'normal', 'FontSize', 9);
legend(ax, 'Location', 'northeast', 'Box', 'off');
ax = nexttile(tl); hold(ax, 'on');
ff = logspace(-1, log10(20), 400);
cz = arc_n(3);
zs = [0.1 zeta 1.0];
for q = 1:3
    plot(ax, ff, T_th(ff/f_n, zs(q)), 'Color', cz(q,:), 'LineWidth', 1.3, ...
         'DisplayName', sprintf('\\zeta = %.2f', zs(q)));
end
plot(ax, f_test, T_sim, 'ko', 'MarkerSize', 5, 'DisplayName', sprintf('simulated (\\zeta = %.2f)', zeta));
set(ax, 'XScale', 'log', 'YScale', 'log'); xlim(ax, [0.1 20]); ylim(ax, [0.05 10]);
xlabel(ax, 'f [Hz]'); ylabel(ax, '|T| [-]');
title(ax, strrep(sprintf('(b) Transmissibility, f_n = %.2f Hz', f_n), '.', ','), 'FontWeight', 'normal', 'FontSize', 9);
legend(ax, 'Location', 'southwest', 'Box', 'off');
export_figure(fig, '31_suspension', 13.1, 4.9);   % printed size (0.82 x 16 cm)

%% Local functions
function [t, z0, a0, acc, rel, l] = reponse_marche(f_n, zeta, h, v, r, dt)
% Response of the tray (moving base) when the wheel climbs a step
l  = sqrt(2*r*h - h^2);                        % length over which the wheel centre rises
T  = l/v;
t  = (0:dt:max(0.8, T + 6/f_n))';
z0 = h/2*(1 - cos(pi*min(t, T)/T));            % displacement of the chassis
dz0 = (t < T).*h/2*pi/T.*sin(pi*t/T);
a0 = (t < T).*h/2*(pi/T)^2.*cos(pi*t/T);       % acceleration of the chassis = fixed tray
[acc, rel] = base_excitee(f_n, zeta, z0, dz0, dt);
end

function [acc, rel] = base_excitee(f_n, zeta, z0, dz0, dt)
% m z'' = -k (z - z0) - c (z' - z0'), exact discretisation (zero-order hold)
w = 2*pi*f_n;
Ac = [0 1; -w^2 -2*zeta*w];  Bc = [0 0; w^2 2*zeta*w];
M = expm([Ac Bc; zeros(2,4)]*dt);
Ad = M(1:2,1:2); Bd = M(1:2,3:4);
N = numel(z0); X = zeros(2, N);
for k = 1:N-1
    X(:,k+1) = Ad*X(:,k) + Bd*[z0(k); dz0(k)];
end
rel = X(1,:)' - z0;
acc = -w^2*rel - 2*zeta*w*(X(2,:)' - dz0);
end

function T = transmissibilite(f, f_n, zeta, dt)
% Acceleration amplitude of the tray / of the floor, in steady state
dtf = min(dt, 1/(200*f));
t = (0:dtf:30/f + 10/f_n)';
z0 = sin(2*pi*f*t); dz0 = 2*pi*f*cos(2*pi*f*t);
[acc, ~] = base_excitee(f_n, zeta, z0, dz0, dtf);
fin = t > t(end) - 5/f;
T = max(abs(acc(fin)))/(2*pi*f)^2;
end
