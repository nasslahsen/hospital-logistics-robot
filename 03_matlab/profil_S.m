%% profil_S.m
% Tache 3 (partie 1) : profil de vitesse a jerk limite (profil en S)
% Deplacement point a point de duree minimale avec |v| <= v_max, |a| <= a_max,
% |j| <= j_max ; formules analytiques comparees a une integration numerique.
%   essai 1 : couloir de l'aile (17,8 m a 1 m/s), profil en S contre trapeze
%   essai 2 : variation de j_max
%   essai 3 : deplacement court ou ni a_max ni v_max ne sont atteints
% Lancer depuis 03_matlab. Unites SI.

clear; close all;
run('parametres.m')
[palette, arc_n] = style_rapport();
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
fid = fopen(fullfile(dossier_notes, 'T3_resultats_profil.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

j_S = j_max;            % jerk retenu (parametres.m)
D1  = 38.7 - 20.9;      % longueur du couloir de l'aile (trajectoire.m) [m]
dt  = 1e-3;             % pas d'integration [s]

%% Essai 1 : nominal
S  = profil(D1, v_couloir, a_max, j_S);
Tr = profil(D1, v_couloir, a_max, Inf);       % trapeze (jerk infini)
[t, j, a, v, s] = simuler(S, dt);
ecrire('--- Essai 1 : couloir D = %.1f m, v_max = %.1f m/s, a_max = %.2f m/s^2, j_max = %.2f m/s^3 ---\n', ...
       D1, v_couloir, a_max, j_S);
ecrire('Profil en S : t_j = %.3f s, t_a = %.3f s, t_v = %.3f s, duree T = %.3f s\n', S.tj, S.ta, S.tv, S.T);
ecrire('Trapeze     : duree T = %.3f s ; allongement du profil en S : %.3f s (+%.1f %%)\n', ...
       Tr.T, S.T - Tr.T, 100*(S.T/Tr.T - 1));
ecrire('Mise en vitesse 0 -> v_max : %.2f s (trapeze %.2f s)\n', 2*S.tj + S.ta, Tr.ta);
ecrire('Simulation : distance finale %.5f m (erreur %.2e m), vitesse finale %.1e m/s\n', ...
       s(end), s(end) - D1, v(end));
ecrire('            max|a| = %.4f m/s^2, max|j| = %.3f m/s^3, max v = %.4f m/s\n', ...
       max(abs(a)), max(abs(j)), max(v));

%% Essai 2 : variation de j_max
j_tests = [0.25 0.5 1 2 Inf];
ecrire('\n--- Essai 2 : variation de j_max (D = %.1f m) ---\n', D1);
ecrire('  j_max [m/s^3]  duree [s]  allongement [%%]  mise en vitesse [s]\n');
for jj = j_tests
    P = profil(D1, v_couloir, a_max, jj);
    ecrire('  %10.2f  %9.2f  %14.1f  %16.2f\n', jj, P.T, 100*(P.T/Tr.T - 1), 2*P.tj + P.ta);
end

%% Essai 3 : deplacement court (limite)
D3 = 0.2;                                     % recalage devant une porte
P3 = profil(D3, v_couloir, a_max, j_S);
[~, ~, a3, v3, s3] = simuler(P3, dt);
ecrire('\n--- Essai 3 : deplacement court D = %.1f m ---\n', D3);
ecrire('Acceleration atteinte %.3f m/s^2 (a_max %.2f), vitesse atteinte %.3f m/s (v_max %.1f), duree %.2f s\n', ...
       P3.A, a_max, P3.V, v_couloir, P3.T);
ecrire('Simulation : distance finale %.5f m (erreur %.2e m), max v = %.4f m/s, max|a| = %.4f m/s^2\n', ...
       s3(end), s3(end) - D3, max(v3), max(abs(a3)));
fclose(fid);

%% Figure : profil en S et trapeze sur le couloir
[tt, ~, at, vt] = simuler(Tr, dt);
fig = figure;
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
noms = {'(a) Vitesse', '(b) Accélération', '(c) Jerk du profil en S'};
ylab = {'v [m/s]', 'a [m/s^2]', 'j [m/s^3]'};
yS = {v, a, j}; yT = {vt, at, []};
ax = gobjects(1,3);
for k = 1:3
    ax(k) = nexttile(tl); hold(ax(k), 'on');
    if ~isempty(yT{k})
        plot(ax(k), tt, yT{k}, '--', 'Color', palette(9,:), 'LineWidth', 1.1, 'DisplayName', 'trapèze');
    end
    plot(ax(k), t, yS{k}, 'Color', palette(1,:), 'LineWidth', 1.4, 'DisplayName', 'profil en S');
    xlabel(ax(k), 't [s]'); ylabel(ax(k), ylab{k});
    title(ax(k), noms{k}, 'FontWeight', 'normal', 'FontSize', 9);
    xlim(ax(k), [0 ceil(S.T)]);
end
ylim(ax(1), [0 1.15]); ylim(ax(2), [-0.4 0.4]); ylim(ax(3), [-0.7 0.7]);
yline(ax(2), [-a_max a_max], ':', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
legend(ax(1), 'Location', 'south', 'Box', 'off');
exporter_figure(fig, '30_profil-s', 13.1, 4.5);   % taille d'impression (0,82 x 16 cm)

%% Fonctions locales
function P = profil(D, V, A, J)
% Profil en S symetrique de duree minimale pour un deplacement D partant et
% finissant a l'arret. Phases : jerk +J (tj), a constante (ta), jerk -J (tj),
% croisiere (tv), puis la meme chose en sens inverse.
P.D = D; P.J = J;
Ve = V;
if 2*d_acc(V, A, J) > D                         % v_max non atteinte : vitesse de pointe reduite
    Ve = fzero(@(Vx) 2*d_acc(Vx, A, J) - D, [1e-9 V]);
end
[tj, ta, Ae] = phase_acc(Ve, A, J);
P.tj = tj; P.ta = ta; P.A = Ae; P.V = Ve;
P.tv = (D - 2*d_acc(Ve, A, J))/Ve;
P.T  = 2*(2*tj + ta) + P.tv;
end

function d = d_acc(V, A, J)
% Distance de mise en vitesse 0 -> V (profil symetrique : vitesse moyenne V/2)
[tj, ta] = phase_acc(V, A, J);
d = V*(2*tj + ta)/2;
end

function [tj, ta, Ae] = phase_acc(V, A, J)
% Mise en vitesse 0 -> V a jerk J et acceleration bornee par A
if isinf(J)
    tj = 0; ta = V/A; Ae = A;
elseif V*J >= A^2
    tj = A/J; ta = V/A - A/J; Ae = A;
else                                            % A n'est pas atteinte
    tj = sqrt(V/J); ta = 0; Ae = J*tj;
end
end

function [t, j, a, v, s] = simuler(P, dt)
% Integration exacte a jerk (ou acceleration) constant sur chaque pas ;
% la valeur du pas est prise en son milieu.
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
