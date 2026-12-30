%% motor_sizing.m
% Task 4: sizing of the motor drive of one wheel
% Force at the wheel = rolling + slope + acceleration (mass and reflected inertias).
%   test 1: four operating cases at full load, at 1 m/s
%   test 2: sensitivity to C_rr and to the slope
%   test 3: holding on the ramp (brake) and deceleration available with the brake
% Check: acceleration found again by simulating a start on the ramp.
% Components (manufacturer catalogues, values read on 10 December 2026):
%   motor     maxon EC 45 flat 70 W, 24 V, 651614
%   gearbox   maxon GP 42 C 36:1, 2 stages, 260552
%   encoder   maxon MILE 1024 CPT, 2 channels, 673026 (was 613320)
%   brake     Kendrion INTORQ BFK551 size 05, 24 V, 4 Nm, on the wheel shaft
% Run from the matlab folder. SI units.

clear; close all;
run('parameters.m')
[palette, ~] = report_style();
dossier_notes = 'results';
fid = fopen(fullfile(dossier_notes, 'motor_sizing.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

%% Catalogue values
mot.n0   = 5600;      % no-load speed [rpm]
mot.Mn   = 0.134;     % nominal torque (max continuous) [N.m]
mot.Mb   = 1.690;     % stall torque [N.m]
mot.nN   = 4750;      % speed at nominal torque [rpm]
mot.grad = (mot.n0 - mot.nN)/(1e3*mot.Mn);   % line through the nominal point [rpm per mN.m]
                      % (6.34; the gradient of the sheet, 3.35, would give 5151 rpm at M_N instead of 4750)
mot.kt   = 0.0404;    % torque constant [N.m/A]
mot.In   = 3.29;      % nominal current [A]
mot.J    = 181e-7;    % rotor inertia [kg.m^2]
red.i    = 36;        % gear ratio
red.eta  = 0.81;      % max efficiency
red.Mc   = 7.5;       % max continuous output torque [N.m]
red.Mi   = 11.3;      % max intermittent output torque [N.m]
red.J    = 5e-7;      % inertia reflected to the input [kg.m^2]
red.nmax = 8000;      % max input speed [rpm]
cod.CPT  = 1024;      % pulses per turn and per channel
frein.M  = 4.0;       % brake torque (dynamic, M2) [N.m]
J_roue   = 0.5*1.0*r^2;  % solid wheel of 1 kg (assumption) [kg.m^2]

%% Equivalent mass (translation + rotation of both drives)
J_ch  = (mot.J + red.J)*red.i^2/red.eta + J_roue;    % inertia reflected to one wheel
m_eq  = m + n_roues_motrices*J_ch/r^2;
ecrire('--- Equivalent mass ---\n');
ecrire('m = %.0f kg; inertia reflected per wheel %.4f kg.m^2; m_eq = %.1f kg (+%.1f %%)\n', ...
       m, J_ch, m_eq, 100*(m_eq/m - 1));

%% Test 1: operating cases
noms   = {'corridor, 1 m/s', 'acceleration, flat', 'ramp, 1 m/s', 'start on the ramp'};
pentes = [0 0 pente pente];
accs   = [0 a_max 0 a_max];
w_roue = v_couloir/r;
n_mot  = w_roue*red.i*60/(2*pi);
ecrire('\n--- Test 1: operating cases (full load, m = %.0f kg, C_rr = %.3f) ---\n', m, C_rr);
ecrire('Speed at 1 m/s: wheel %.2f rad/s (%.1f rpm), motor %.0f rpm\n', w_roue, w_roue*60/(2*pi), n_mot);
ecrire('  case                    F_roll  F_slope  F_acc  F_tot [N]  T_wheel [N.m] T_mot [mN.m]  P_wheel [W]\n');
F = zeros(4, 3); C_mot = zeros(4,1); C_roue = C_mot;
for k = 1:4
    th = atan(pentes(k));
    F(k,:) = [C_rr*m*g*cos(th), m*g*sin(th), m_eq*accs(k)];
    C_roue(k) = sum(F(k,:))*r/n_roues_motrices;
    C_mot(k)  = C_roue(k)/(red.i*red.eta);
    ecrire('  %-22s  %6.1f  %7.1f  %5.1f  %9.1f  %12.2f  %12.0f  %10.1f\n', noms{k}, F(k,:), sum(F(k,:)), ...
           C_roue(k), 1e3*C_mot(k), C_roue(k)*w_roue);
end
n_dispo = @(M) mot.n0 - mot.grad*1e3*M;        % characteristic at 24 V [rpm]
ecrire('Continuous torque (ramp at 1 m/s): %.0f mN.m = %.0f %% of the motor nominal (%.0f mN.m)\n', ...
       1e3*C_mot(3), 100*C_mot(3)/mot.Mn, 1e3*mot.Mn);
ecrire('Peak torque (start on the ramp): %.0f mN.m = %.2f x nominal, %.0f %% of the stall torque\n', ...
       1e3*C_mot(4), C_mot(4)/mot.Mn, 100*C_mot(4)/mot.Mb);
ecrire('Current: continuous %.2f A, peak %.1f A (nominal %.2f A)\n', C_mot(3)/mot.kt, C_mot(4)/mot.kt, mot.In);
ecrire('Speed possible at 24 V under the peak torque: %.0f rpm (needed %.0f); margin %.0f %%\n', ...
       n_dispo(C_mot(4)), n_mot, 100*(n_dispo(C_mot(4))/n_mot - 1));
ecrire('Speed possible at 24 V in a steady climb: %.0f rpm; margin %.0f %%\n', n_dispo(C_mot(3)), 100*(n_dispo(C_mot(3))/n_mot - 1));
% Start on the ramp with the S-curve: the acceleration drops from v_s = v_max - a_max^2/(2 j_max)
v_s  = v_couloir - a_max^2/(2*j_max);
v_p  = linspace(v_s, v_couloir, 1000);
M_p  = C_mot(3) + (C_mot(4) - C_mot(3))*sqrt(2*j_max*(v_couloir - v_p))/a_max;
res  = min(n_dispo(M_p) - n_mot*v_p/v_couloir);
ecrire('S-curve: peak torque up to %.2f m/s, or %.0f rpm; smallest margin at the end of the profile %.0f rpm\n', ...
       v_s, n_mot*v_s/v_couloir, res);
ecrire('Highest torque at which 1 m/s can still be reached at 24 V: %.0f mN.m\n', (mot.n0 - n_mot)/mot.grad);
ecrire('Gearbox: output %.2f N.m at the peak (intermittent %.1f, continuous %.1f), input %.0f rpm (max %.0f)\n', ...
       C_roue(4), red.Mi, red.Mc, n_mot, red.nmax);
ecrire('Mechanical power per wheel: continuous %.1f W, peak %.1f W; peak electrical about %.0f W\n', ...
       C_roue(3)*w_roue, C_roue(4)*w_roue, C_roue(4)*w_roue/(red.eta*0.85));
ecrire('Encoder: %d CPT x 4 x %d = %d pulses per wheel turn, or %.1f micrometres at the wheel\n', ...
       cod.CPT, red.i, 4*cod.CPT*red.i, 1e6*2*pi*r/(4*cod.CPT*red.i));

% Range of possible ratios: continuous torque <= nominal, and climbing the ramp at 1 m/s
i_min = C_roue(3)/(red.eta*mot.Mn);
i_max = fzero(@(i) w_roue*i*60/(2*pi) - n_dispo(C_roue(3)/(i*red.eta)), 38);
ecrire('Allowed gear ratio: %.1f <= i <= %.1f (chosen %d)\n', i_min, i_max, red.i);

%% Test 2: sensitivity
ecrire('\n--- Test 2: peak motor torque (start on the ramp) against C_rr and the slope [mN.m] ---\n');
Crr_t = [0.015 0.03 0.06]; p_t = [0.05 0.08 0.10];
ecrire('  C_rr \\ slope  %s\n', sprintf('%9.0f %%', 100*p_t));
for i = 1:numel(Crr_t)
    th = atan(p_t);
    Ft = Crr_t(i)*m*g*cos(th) + m*g*sin(th) + m_eq*a_max;
    ecrire('  %12.3f  %s\n', Crr_t(i), sprintf('%11.0f', 1e3*Ft*r/n_roues_motrices/(red.i*red.eta)));
end
th = atan(p_t);
C_cont_p = (C_rr*m*g*cos(th) + m*g*sin(th))*r/n_roues_motrices/(red.i*red.eta);
ecrire('Continuous torque on the ramp at 1 m/s: %s mN.m (nominal %.0f)\n', sprintf('%6.0f', 1e3*C_cont_p), 1e3*mot.Mn);
p_lim = fzero(@(p) (C_rr*m*g*cos(atan(p)) + m*g*sin(atan(p)))*r/n_roues_motrices/(red.i*red.eta) - mot.Mn, 0.05);
ecrire('Steepest slope held continuously at 1 m/s: %.1f %%\n', 100*p_lim);
Cr2 = 0.06; th5 = atan(pente);
C_rug = (Cr2*m*g*cos(th5) + m*g*sin(th5))*r/n_roues_motrices/(red.i*red.eta);
p_rug = fzero(@(p) (Cr2*m*g*cos(atan(p)) + m*g*sin(atan(p)))*r/n_roues_motrices/(red.i*red.eta) - mot.Mn, 0.03);
ecrire('C_rr 0.06, %.0f %% ramp at 1 m/s: %.0f mN.m continuous (%.0f %% of nominal, %.2f A); slope held continuously %.1f %%\n', ...
       100*pente, 1e3*C_rug, 100*C_rug/mot.Mn, C_rug/mot.kt + 0.27, 100*p_rug);
k_s = C_rug/mot.Mn; tau_b = 43.1;            % thermal time constant of the winding [s] (sheet)
k_i = (C_rug/mot.kt + 0.27)/3.29;            % ratio of the currents (no-load current included, I_N = 3.29 A)
ecrire('Climbing time allowed (cold winding): %.0f s from the torque ratio (%.0f %%), %.0f s from the current ratio (%.0f %%)\n', ...
       tau_b*log(k_s^2/(k_s^2-1)), 100*k_s, tau_b*log(k_i^2/(k_i^2-1)), 100*k_i);

%% Test 3: brake
M_maint = m*g*sin(theta)*r/n_roues_motrices;   % without the help of the rolling resistance (worst case)
ecrire('\n--- Test 3: Kendrion INTORQ BFK551-05 brake (%.1f N.m per wheel) ---\n', frein.M);
ecrire('Holding torque on the %.0f %% ramp at full load: %.2f N.m per wheel; safety factor %.2f\n', ...
       100*pente, M_maint, frein.M/M_maint);
ecrire('One brake out of two: %.2f N.m available for %.2f N.m needed\n', frein.M, n_roues_motrices*M_maint);
p_max_frein = tan(asin(min(1, n_roues_motrices*frein.M/(r*m*g))));
ecrire('Steepest slope held by both brakes: %.1f %%\n', 100*p_max_frein);
F_frein = n_roues_motrices*frein.M/r;
a_plat  = (F_frein + C_rr*m*g)/m_eq;
a_desc  = (F_frein + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('Deceleration with the brakes alone: %.2f m/s^2 on the flat, %.2f m/s^2 down the ramp\n', a_plat, a_desc);

%% Test 4: further checks (Kendrion BFK551 and maxon sheets)
ecrire('\n--- Test 4: further checks ---\n');
% 4a. Lowest voltage to finish the start on the ramp at 1 m/s, and climbing speed if the voltage drops
kn = mot.n0/24;                                     % speed constant [rpm/V]
v_U = @(U) (n_dispo(C_mot(3)) - kn*(24 - U))*2*pi/60/red.i*r;
ecrire('Lowest voltage at the terminals: %.1f V (start with the S-curve); steady climb at 21 V: %.2f m/s, at 20 V: %.2f m/s\n', ...
       24 - res/kn, v_U(21), v_U(20));
% 4b. Heating: lower efficiency and RMS torque over the trip
eta_bas = 0.75;
C_rampe_bas = C_mot(3)*red.eta/eta_bas;
T2 = load(fullfile(dossier_notes, 'path_tracking.mat'), 'S1');
C_mis = abs(C_rr*m*g + m_eq*T2.S1.alon)*r/n_roues_motrices/(red.i*eta_bas);
C_rms = sqrt(mean(C_mis.^2)); T_mis = T2.S1.t(end);
L_rampe_max = v_couloir*T_mis*(mot.Mn^2 - C_rms^2)/(C_rampe_bas^2 - mot.Mn^2);
ecrire('Efficiency %.2f: torque on the ramp %.0f mN.m (%.0f %% of nominal)\n', eta_bas, 1e3*C_rampe_bas, 100*C_rampe_bas/mot.Mn);
ecrire('RMS torque over the trip on the flat (%.0f s): %.0f mN.m (%.0f %% of nominal); extra ramp allowed: %.0f m\n', ...
       T_mis, 1e3*C_rms, 100*C_rms/mot.Mn, L_rampe_max);
% 4c. Grip: driving wheels carrying a fraction f_mot of the weight (assumption)
f_mot = 0.5;
N_mot = f_mot*m*g*cos(theta);
F_frein_tot = n_roues_motrices*frein.M/r;
ecrire('Grip (driving wheels at %.0f %% of the weight): mu >= %.2f in traction (start on the ramp), %.2f when braking\n', ...
       100*f_mot, sum(F(4,:))/N_mot, F_frein_tot/N_mot);
% 4e. Stability: centre of gravity above the axle (assumption), diamond support (simulation model)
h_G = 0.50; x_f = 0.27;                             % height of the centre of gravity, distance from axle to caster [m]
ecrire('Tipping over: %.1f m/s^2 when braking downhill, %.1f in a turn, %.1f diagonally (worst case)\n', ...
       g*(cos(theta)*x_f/h_G - sin(theta)), g*(b/2)/h_G, g*(b/2)*x_f/hypot(b/2, x_f)/h_G);
% 4d. Brake: energy per emergency stop (down the ramp at 1 m/s, full load)
d_fr = v_couloir^2/(2*a_desc);
E_fr = (0.5*m_eq*v_couloir^2 + m*g*sin(theta)*d_fr - C_rr*m*g*cos(theta)*d_fr)/n_roues_motrices;
QE = 1800; t1 = 0.027; Sh_ue = 80;                  % BFK551-05, 4 N.m: Kendrion manual, table 4
ecrire('Brake: %.0f J per brake and per emergency stop (QE = %.0f J, margin x%.0f); wheel speed %.0f rpm (M_K given at 100 rpm)\n', ...
       E_fr, QE, QE/E_fr, w_roue*60/(2*pi));
ecrire('Brake: closing t1 = %.0f ms (included in the 80 ms control + brake of stopping_distance.m); %.0f stops/h allowed at QE\n', ...
       1e3*t1, Sh_ue);

%% Check: simulated start on the ramp (constant motor torque)
dt = 1e-3; t = 0:dt:3; v = zeros(size(t));
F_mot = n_roues_motrices*C_mot(4)*red.i*red.eta/r;
for k = 1:numel(t)-1
    v(k+1) = v(k) + (F_mot - C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq*dt;
end
a_sim = (v(end) - v(1))/t(end);
ecrire('\n--- Check: simulated start on the ramp ---\n');
ecrire('Acceleration obtained %.4f m/s^2 for a target of %.2f (difference %.1e)\n', a_sim, a_max, abs(a_sim - a_max));
%% Test 5: wheel module (coupling, keys, bearings, current limit)
% KTR ROTEX GS catalogue, size 14, spider 98 Sh A: T_KN 12.5 N.m, T_Kmax 25 N.m;
% hubs 1.0 (aluminium) of 11 mm, bores 12 and 15 mm. EPOS4 limited to 5 A.
I_lim  = 5.0;                              % current limit of the drive [A]
k_choc = 2;                                % shock factor (coupling and keys)
T_sort = I_lim*mot.kt*red.i*red.eta;       % highest output torque [N.m] (without I0: upper bound for the coupling)
I0     = 0.27;                             % no-load current [A] (EC 45 flat sheet)
T_util = (I_lim - I0)*mot.kt*red.i*red.eta; % useful torque for the acceleration [N.m]
ecrire('--- Wheel module ---\n');
ecrire('Output torque at %.1f A: %.2f N.m (GP 42 C: %.1f N.m); with shock: %.1f N.m (T_Kmax 25)\n', ...
       I_lim, T_sort, red.Mi, k_choc*T_sort);
% Keys: p = 2T/(d t2 l), 11 mm of contact in the hub
cl = [12 1.8; 15 2.3];                     % [d, t2] in mm (DIN 6885: 4x4 on 12, 5x5 on 15)
for k = 1:2
    p_cl = 2*T_sort/(cl(k,1)*1e-3*cl(k,2)*1e-3*11e-3)/1e6;
    ecrire('Key on %2d mm: %.0f MPa, %.0f MPa with shock\n', cl(k,1), p_cl, k_choc*p_cl);
end
% 6004-2RS bearings: 32 mm between bearings, 30 mm of overhang
F_ext  = 319*(32 + 30)/32;
ecrire('Outer bearing: %.0f N, L10 = %.2e turns (C = 9950 N)\n', F_ext, (9950/F_ext)^3*1e6);
% Rough floor (C_rr = 0.06) on the ramp with the 5 A limit
F_dispo = n_roues_motrices*T_util/r;
F_res   = 0.06*m*g*cos(atan(pente)) + m*g*sin(atan(pente));
ecrire('C_rr 0.06 on the ramp: possible acceleration %.2f m/s^2\n', (F_dispo - F_res)/m_eq);
F_75 = n_roues_motrices*(I_lim - I0)*mot.kt*red.i*0.75/r;
F_l  = C_rr*m*g*cos(atan(pente)) + m*g*sin(atan(pente));
ecrire('Efficiency 75 %%, smooth floor, on the ramp: possible acceleration %.2f m/s^2; peak needed %.2f A\n', ...
       (F_75 - F_l)/m_eq, 0.186*red.eta/0.75/mot.kt + I0);
ecrire('Brake test: %.1f N.m at the wheel, %.2f A at the motor (efficiency 75 %%)\n', 0.9*frein.M, 0.9*frein.M/(red.i*0.75)/mot.kt + I0);

fclose(fid);

%% Figure 40: breakdown of the forces and operating points
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
noms_f = {'1  corridor 1 m/s', '2  acceleration', '3  ramp 1 m/s', '4  start on ramp'};
cats = reordercats(categorical(noms_f), noms_f);
bh = barh(ax, cats, F, 'stacked', 'BarWidth', 0.6, 'EdgeColor', 'none');
bh(1).FaceColor = palette(9,:); bh(2).FaceColor = palette(3,:); bh(3).FaceColor = palette(1,:);
set(ax, 'YDir', 'reverse');
xlabel(ax, 'total traction force [N]'); xlim(ax, [0 175]);
for k = 1:4
    text(ax, sum(F(k,:)) + 3, cats(k), sprintf('%.0f N', sum(F(k,:))), 'FontSize', 8, 'VerticalAlignment', 'middle');
end
legend(ax, {'rolling', 'slope', 'acceleration'}, 'Location', 'southoutside', 'Orientation', 'horizontal', 'Box', 'off');
title(ax, '(a) Traction force', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on');
Mv = linspace(0, 0.45, 50);
plot(ax, 1e3*Mv, n_dispo(Mv), 'Color', palette(9,:), 'LineWidth', 1.2, 'DisplayName', 'motor at 24 V');
xline(ax, 1e3*mot.Mn, '--', {'nominal', 'torque'}, 'Color', palette(5,:), 'LineWidth', 1.2, 'FontSize', 7, 'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
n_pt = n_mot*[1; 1; 1; v_s/v_couloir];   % case 4: end of the constant acceleration (S-curve)
plot(ax, 1e3*M_p, n_mot*v_p/v_couloir, 'Color', palette(1,:), 'LineWidth', 1.2, 'DisplayName', 'start on the ramp');
plot(ax, 1e3*C_mot, n_pt, 'o', 'MarkerSize', 7, 'MarkerFaceColor', palette(1,:), ...
     'MarkerEdgeColor', 'none', 'DisplayName', 'cases 1 to 4');

for k = 1:4
    text(ax, 1e3*C_mot(k), n_pt(k) - 200, sprintf('%d', k), 'FontSize', 8, 'HorizontalAlignment', 'center');   % the figure of the report comes from another script, with the same values
end
xlabel(ax, 'motor torque [mN\cdotm]'); ylabel(ax, 'motor speed [rpm]');
xlim(ax, [0 450]); ylim(ax, [3000 6600]);
lg = legend(ax, 'Location', 'northeast', 'Box', 'off'); lg.ItemTokenSize = [14 8];
title(ax, '(b) Operating points', 'FontWeight', 'normal', 'FontSize', 8);
export_figure(fig, '40_motor-sizing', 12.5, 5.6);   % printed size (0.78 x 16 cm)
