%% thermal_budget.m
% Task 6: keep the insulated box between 2 and 8 degC for 45 min
% One-capacity model: C dT/dt = U A (T_ext - T) + losses when opened
%   C: ice packs (water gel, sensible heat) + contents
%   U = lambda / e (PIR foam), A = mean surface of the walls
%   opening: the inside air is replaced
%   test 1: chosen box, T_ext = 30 degC, 6 openings
%   test 2: sensitivity to T_ext and to the insulation thickness
%   test 3: longest autonomy (time to reach 8 degC)
% Check: simulation without opening compared with the exact exponential solution.
% Run from the matlab folder. SI units.

clear; close all;
run('parameters.m')
[palette, ~] = report_style();
dossier_notes = 'results';
fid = fopen(fullfile(dossier_notes, 'thermal_budget.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Assumptions and data
Li = 0.40; li = 0.30; hi = 0.25;   % useful inner volume [m] (assumption: 4 tube racks)
e      = 0.040;   % foam thickness [m]
lambda = 0.022;   % PIR conductivity declared under EN 13165 [W/(m.K)]
rho_m  = 40;      % density of the foam [kg/m^3]
m_gel  = 2.0;     % ice packs [kg] (assumption)
cp_eau = 4186;    % specific heat of water [J/(kg.K)]
m_ech  = 1.0;     % tubes and racks [kg] (assumption)
cp_ech = 3000;    % mean specific heat of tubes + racks [J/(kg.K)] (assumption)
m_coque = 2.0;    % rigid polypropylene shell and lid [kg] (assumption)
T0     = 3;       % starting temperature (ice packs taken from a laboratory fridge) [degC]
T_ext_n = T_ext;  % corridor without cooling in summer (parameters.m)
n_ouv  = 6;       % lid openings during the trip (assumption)
rho_air = 1.2; cp_air = 1005;

geo = @(e) deal(2*(Li*li + Li*hi + li*hi), ...
               2*((Li+2*e)*(li+2*e) + (Li+2*e)*(hi+2*e) + (li+2*e)*(hi+2*e)));
[A_int, A_ext] = geo(e);
A  = (A_int + A_ext)/2;
UA = lambda/e*A;
C  = m_gel*cp_eau + m_ech*cp_ech;
V_air = Li*li*hi;
E_ouv = rho_air*cp_air*V_air;                  % energy per opening, per kelvin of difference [J/K]
V_mousse = (Li+2*e)*(li+2*e)*(hi+2*e) - V_air;
m_cont = m_coque + rho_m*V_mousse + m_gel;
ecrire('--- Box ---\n');
ecrire('Inside %.0f x %.0f x %.0f cm (%.0f L), PIR foam %.0f mm, mean area %.3f m^2, UA = %.3f W/K\n', ...
       100*Li, 100*li, 100*hi, 1e3*V_air, 1e3*e, A, UA);
ecrire('Heat capacity C = %.0f J/K (gel %.1f kg, contents %.1f kg); time constant C/UA = %.1f h\n', ...
       C, m_gel, m_ech, C/UA/3600);
ecrire('Mass of the equipped box: %.2f kg (shell %.1f, foam %.2f, gel %.1f)\n', m_cont, m_coque, rho_m*V_mousse, m_gel);

%% Test 1
[~, T] = simuler(C, UA, E_ouv, T0, T_ext_n, n_ouv, t_froid);
ecrire('\n--- Test 1: T_ext = %.0f degC, %d openings, %.0f min ---\n', T_ext_n, n_ouv, t_froid/60);
ecrire('Final temperature %.2f degC (limit %.0f); margin %.2f K\n', T(end), T_max, T_max - T(end));
Q_par = UA*(T_ext_n - mean(T))*t_froid; Q_ouv = n_ouv*E_ouv*(T_ext_n - mean(T));
ecrire('Heat gained: walls %.1f kJ, openings %.1f kJ (%.0f %%)\n', Q_par/1e3, Q_ouv/1e3, 100*Q_ouv/(Q_par + Q_ouv));
ecrire('Mean heat flow through the walls: %.2f W\n', Q_par/t_froid);

%% Test 2
ecrire('\n--- Test 2: temperature after 45 min [degC] ---\n');
Tes = [25 30 35 40]; es = [0.02 0.03 0.04 0.06];
ecrire('  e [mm] \\ T_ext %s\n', sprintf('%8.0f', Tes));
Tf = zeros(numel(es), numel(Tes));
for i = 1:numel(es)
    [Ai, Ae] = geo(es(i));
    for k = 1:numel(Tes)
        [~, Tk] = simuler(C, lambda/es(i)*(Ai + Ae)/2, E_ouv, T0, Tes(k), n_ouv, t_froid);
        Tf(i,k) = Tk(end);
    end
    ecrire('  %6.0f        %s\n', 1e3*es(i), sprintf('%8.2f', Tf(i,:)));
end
fin_gel = @(mg) T_final(mg*cp_eau + m_ech*cp_ech, UA, E_ouv, T0, T_ext_n, n_ouv, t_froid) - T_max;
m_min = fzero(fin_gel, [0.1 5]);
ecrire('Smallest gel mass (e = 40 mm, %.0f degC): %.2f kg\n', T_ext_n, m_min);

%% Test 3: autonomy
[t3, T3] = simuler(C, UA, E_ouv, T0, T_ext_n, 4*n_ouv, 4*3600);
k8 = find(T3 >= T_max, 1);
ecrire('\n--- Test 3: autonomy ---\n');
ecrire('8 degC reached after %.0f min at %.0f degC (one opening every 9.6 min)\n', t3(k8)/60, T_ext_n);

%% Check: no opening, exact solution T = T_ext - (T_ext - T0) exp(-t UA/C)
[tv, Tv] = simuler(C, UA, E_ouv, T0, T_ext_n, 0, t_froid);
T_ex = T_ext_n - (T_ext_n - T0)*exp(-tv*UA/C);
ecrire('\n--- Check ---\nLargest difference between simulation and exact solution: %.1e K\n', max(abs(Tv - T_ex)));
fclose(fid);

%% Figure 60
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
patch(ax, [0 45 45 0], [T_min T_min T_max T_max], palette(2,:), 'FaceAlpha', 0.12, 'EdgeColor', 'none', ...
      'HandleVisibility', 'off');
for k = 1:numel(Tes)
    [tk, Tk] = simuler(C, UA, E_ouv, T0, Tes(k), n_ouv, t_froid);
    lw = 1.2 + 0.6*(Tes(k) == T_ext_n);
    plot(ax, tk/60, Tk, 'Color', palette(k,:), 'LineWidth', lw, 'DisplayName', sprintf('corridor at %d °C', Tes(k)));
end
xlabel(ax, 't [min]'); ylabel(ax, 'inside temperature [°C]');
xlim(ax, [0 45]); ylim(ax, [0 12]);
lg = legend(ax, 'Location', 'northwest', 'Box', 'off', 'NumColumns', 2); lg.ItemTokenSize = [10 8];
title(ax, '(a) 45 min trip, 40 mm insulation', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on');
for i = 1:numel(es)
    plot(ax, Tes, Tf(i,:), '-o', 'Color', palette(i,:), 'LineWidth', 1.3, 'MarkerSize', 4, ...
         'MarkerFaceColor', palette(i,:), 'DisplayName', sprintf('%d mm', round(1e3*es(i))));
end
yline(ax, T_max, '--', 'Color', palette(5,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlabel(ax, 'corridor temperature [°C]'); ylabel(ax, 'after 45 min [°C]');
xlim(ax, [25 40]); ylim(ax, [3 13]);
lg = legend(ax, 'Location', 'northwest', 'Box', 'off', 'NumColumns', 2); lg.ItemTokenSize = [10 8];
title(ax, '(b) Effect of the insulation thickness', 'FontWeight', 'normal', 'FontSize', 8);
export_figure(fig, '60_thermal-budget', 12.2, 4.6);   % printed size (0.76 x 16 cm)

%% Local functions
function [t, T] = simuler(C, UA, E_ouv, T0, T_ext, n_ouv, duree)
% Exact integration between openings; each opening replaces the inside air with corridor air
dt = 1;  t = (0:dt:duree)'; T = zeros(size(t)); T(1) = T0;
t_ouv = round((1:n_ouv)*duree/(n_ouv + 1));
f = exp(-UA*dt/C);
for k = 1:numel(t)-1
    T(k+1) = T_ext - (T_ext - T(k))*f;
    if any(t(k+1) == t_ouv)
        T(k+1) = T(k+1) + E_ouv*(T_ext - T(k+1))/C;
    end
end
end

function y = T_final(varargin)
[~, T] = simuler(varargin{:});
y = T(end);
end
