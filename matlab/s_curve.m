%% s_curve.m
% Task 3 (part 1): speed profile with limited jerk (S-curve)
% Point-to-point move of minimum time with |v| <= v_max, |a| <= a_max,
% |j| <= j_max; analytical formulas compared with a numerical integration.
%   test 1: corridor of the wing (17.8 m at 1 m/s), S-curve against trapezoid
%   test 2: effect of j_max
%   test 3: short move that reaches neither a_max nor v_max
% Run from the matlab folder. SI units.

clear; close all;
run('parameters.m')
[palette, arc_n] = report_style();
dossier_notes = 'results';
fid = fopen(fullfile(dossier_notes, 's_curve.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

j_S = j_max;            % chosen jerk (parameters.m)
D1  = 38.7 - 20.9;      % length of the corridor (path_tracking.m) [m]
dt  = 1e-3;             % integration step [s]

%% Test 1: nominal
S  = profil(D1, v_couloir, a_max, j_S);
Tr = profil(D1, v_couloir, a_max, Inf);       % trapezoid (infinite jerk)
[t, j, a, v, s] = simuler(S, dt);
ecrire('--- Test 1: corridor D = %.1f m, v_max = %.1f m/s, a_max = %.2f m/s^2, j_max = %.2f m/s^3 ---\n', ...
       D1, v_couloir, a_max, j_S);
ecrire('S-curve:   t_j = %.3f s, t_a = %.3f s, t_v = %.3f s, time T = %.3f s\n', S.tj, S.ta, S.tv, S.T);
ecrire('Trapezoid: time T = %.3f s; extra time of the S-curve: %.3f s (+%.1f %%)\n', ...
       Tr.T, S.T - Tr.T, 100*(S.T/Tr.T - 1));
ecrire('Speeding up 0 -> v_max: %.2f s (trapezoid %.2f s)\n', 2*S.tj + S.ta, Tr.ta);
ecrire('Simulation: final distance %.5f m (error %.2e m), final speed %.1e m/s\n', ...
       s(end), s(end) - D1, v(end));
ecrire('            max|a| = %.4f m/s^2, max|j| = %.3f m/s^3, max v = %.4f m/s\n', ...
       max(abs(a)), max(abs(j)), max(v));

%% Test 2: effect of j_max
j_tests = [0.25 0.5 1 2 Inf];
ecrire('\n--- Test 2: effect of j_max (D = %.1f m) ---\n', D1);
ecrire('  j_max [m/s^3]   time [s]  extra time [%%]     speeding up [s]\n');
for jj = j_tests
    P = profil(D1, v_couloir, a_max, jj);
    ecrire('  %10.2f  %9.2f  %14.1f  %16.2f\n', jj, P.T, 100*(P.T/Tr.T - 1), 2*P.tj + P.ta);
end

%% Test 3: short move (limit case)
D3 = 0.2;                                     % lining up in front of a door
P3 = profil(D3, v_couloir, a_max, j_S);
[~, ~, a3, v3, s3] = simuler(P3, dt);
ecrire('\n--- Test 3: short move D = %.1f m ---\n', D3);
ecrire('Acceleration reached %.3f m/s^2 (a_max %.2f), speed reached %.3f m/s (v_max %.1f), time %.2f s\n', ...
       P3.A, a_max, P3.V, v_couloir, P3.T);
ecrire('Simulation: final distance %.5f m (error %.2e m), max v = %.4f m/s, max|a| = %.4f m/s^2\n', ...
       s3(end), s3(end) - D3, max(v3), max(abs(a3)));
fclose(fid);

%% Figure: S-curve and trapezoid on the corridor
[tt, ~, at, vt] = simuler(Tr, dt);
fig = figure;
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
noms = {'(a) Speed', '(b) Acceleration', '(c) Jerk of the S-curve'};
ylab = {'v [m/s]', 'a [m/s^2]', 'j [m/s^3]'};
yS = {v, a, j}; yT = {vt, at, []};
ax = gobjects(1,3);
for k = 1:3
    ax(k) = nexttile(tl); hold(ax(k), 'on');
    if ~isempty(yT{k})
        plot(ax(k), tt, yT{k}, '--', 'Color', palette(9,:), 'LineWidth', 1.1, 'DisplayName', 'trapezoid');
    end
    plot(ax(k), t, yS{k}, 'Color', palette(1,:), 'LineWidth', 1.4, 'DisplayName', 'S-curve');
    xlabel(ax(k), 't [s]'); ylabel(ax(k), ylab{k});
    title(ax(k), noms{k}, 'FontWeight', 'normal', 'FontSize', 9);
    xlim(ax(k), [0 ceil(S.T)]);
end
ylim(ax(1), [0 1.15]); ylim(ax(2), [-0.4 0.4]); ylim(ax(3), [-0.7 0.7]);
yline(ax(2), [-a_max a_max], ':', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
legend(ax(1), 'Location', 'south', 'Box', 'off');
export_figure(fig, '30_s-curve-profile', 13.1, 4.5);   % printed size (0.82 x 16 cm)

%% Local functions
function P = profil(D, V, A, J)
% Symmetric S-curve of minimum time for a move D that starts and
% ends at rest. Phases: jerk +J (tj), constant a (ta), jerk -J (tj),
% cruise (tv), then the same thing in reverse.
P.D = D; P.J = J;
Ve = V;
if 2*d_acc(V, A, J) > D                         % v_max not reached: lower peak speed
    Ve = fzero(@(Vx) 2*d_acc(Vx, A, J) - D, [1e-9 V]);
end
[tj, ta, Ae] = phase_acc(Ve, A, J);
P.tj = tj; P.ta = ta; P.A = Ae; P.V = Ve;
P.tv = (D - 2*d_acc(Ve, A, J))/Ve;
P.T  = 2*(2*tj + ta) + P.tv;
end

function d = d_acc(V, A, J)
% Distance to speed up 0 -> V (symmetric profile: mean speed V/2)
[tj, ta] = phase_acc(V, A, J);
d = V*(2*tj + ta)/2;
end

function [tj, ta, Ae] = phase_acc(V, A, J)
% Speeding up 0 -> V with jerk J and acceleration limited by A
if isinf(J)
    tj = 0; ta = V/A; Ae = A;
elseif V*J >= A^2
    tj = A/J; ta = V/A - A/J; Ae = A;
else                                            % A is not reached
    tj = sqrt(V/J); ta = 0; Ae = J*tj;
end
end

function [t, j, a, v, s] = simuler(P, dt)
% Exact integration with constant jerk (or acceleration) over each step;
% the value of the step is taken in its middle.
if isinf(P.J)
    b = cumsum([P.ta P.tv P.ta]);
    loi = @(tk) P.A*(tk < b(1)) - P.A*(tk >= b(2) & tk < b(3));
else
    b = cumsum([P.tj P.ta P.tj P.tv P.tj P.ta P.tj]);
    signes = [1 0 -1 0 -1 0 1 0];
    loi = @(tk) P.J*signes(find([tk < b, true], 1));
end
t = (0:dt:P.T)'; N = numel(t);
j = zeros(N,1); a = j; v = j; s = j;
for k = 1:N-1
    u = loi(t(k) + dt/2);
    if isinf(P.J)
        a(k) = u;
        v(k+1) = v(k) + a(k)*dt;
        s(k+1) = s(k) + v(k)*dt + a(k)*dt^2/2;
    else
        j(k) = u;
        a(k+1) = a(k) + j(k)*dt;
        v(k+1) = v(k) + a(k)*dt + j(k)*dt^2/2;
        s(k+1) = s(k) + v(k)*dt + a(k)*dt^2/2 + j(k)*dt^3/6;
    end
end
end
