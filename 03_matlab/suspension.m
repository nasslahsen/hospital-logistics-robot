%% suspension.m
% Tache 3 (partie 2) : suspension du support des bacs (1 ddl masse-ressort-amortisseur)
% Excitation verticale du chassis : la roue motrice (rayon r) franchit une marche
% de hauteur h a la vitesse v. Le centre de roue monte sur la longueur
% l = sqrt(2 r h - h^2) ; la montee est representee par une demi-sinusoide
% z0 = h/2 (1 - cos(pi x / l)) (chassis rigide, roue indeformable).
%   essai 1 : marche de 5 mm a 1 m/s, bac fixe contre bac suspendu
%   essai 2 : variation de la hauteur de marche, de la vitesse et de zeta
%   essai 3 : marche haute, la course disponible est depassee (limite du modele lineaire)
% Verification : transmissibilite simulee comparee a la formule analytique.
% Lancer depuis 03_matlab. Unites SI.

clear; close all;
run('parametres.m')
[palette, arc_n] = style_rapport();
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
fid = fopen(fullfile(dossier_notes, 'T3_resultats_suspension.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Hypotheses (a justifier dans le rapport)
m_s    = 10;        % masse suspendue : un bac de prelevements plein [kg] (hypothese)
course = 0.010;     % debattement disponible dans le tiroir, +/- [m] (hypothese)
h_nom  = 0.005;     % marche nominale : ecart de niveau d'un seuil d'ascenseur, +/- 5 mm (KONE TranSys)
v_nom  = v_couloir; % franchissement a la vitesse maximale (cas le plus severe)
dt     = 1e-4;      % pas de simulation [s]

fleche_max = 0.020; % fleche statique admise sous le poids du bac (ressort sans precharge) [m] (hypothese)
T_lim      = 2;     % amplification admise a la resonance [-] (hypothese)
h_max      = 0.010; % marche la plus haute a absorber sans butee [m]

%% Choix de f_n et zeta sur une grille
% Objectif : pic d'acceleration minimal sur la marche nominale, avec
%   - debattement <= course sur la marche de h_max a v_nom,
%   - fleche statique g/w_n^2 <= fleche_max (donc f_n >= f_min),
%   - amplification maximale de la transmissibilite <= T_lim.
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
A_ok(X_pic > course | f_grille < f_min | T_max > T_lim) = Inf;
[~, idx] = min(A_ok(:)); [i0, k0] = ind2sub(size(A_ok), idx);
f_n = f_grille(k0); zeta = z_grille(i0);
w_n = 2*pi*f_n; k_s = m_s*w_n^2; c_s = 2*zeta*m_s*w_n;
ecrire('--- Choix (grille f_n %.2f a %.2f Hz, zeta %.2f a %.2f) ---\n', f_grille(1), f_grille(end), z_grille(1), z_grille(end));
ecrire('Critere : pic d''acceleration minimal sur la marche nominale, avec debattement <= %.0f mm sur %.0f mm,\n', 1e3*course, 1e3*h_max);
ecrire('          fleche statique <= %.0f mm (f_n >= %.2f Hz), amplification <= %.1f\n', 1e3*fleche_max, f_min, T_lim);
ecrire('Sans ces deux dernieres contraintes, l''optimum serait au coin le plus souple de la grille (%.2f Hz, zeta %.2f)\n', ...
       f_grille(1), z_grille(1));
ecrire('Amplification a la resonance pour zeta retenu : %.2f\n', T_max(i0));
ecrire('Retenu : f_n = %.2f Hz, zeta = %.2f -> k = %.0f N/m, c = %.1f N.s/m (m_s = %.0f kg)\n', f_n, zeta, k_s, c_s, m_s);
ecrire('Fleche statique sans precharge : %.1f mm\n', 1e3*m_s*g/k_s);

%% Essai 1 : nominal
[t, z0, a0, acc, rel, l] = reponse_marche(f_n, zeta, h_nom, v_nom, r, dt);
a0_th = h_nom/2*(pi*v_nom/l)^2;               % pic analytique de la demi-sinusoide
ecrire('\n--- Essai 1 : marche %.0f mm a %.1f m/s ---\n', 1e3*h_nom, v_nom);
ecrire('Longueur de montee l = %.1f mm, duree %.1f ms\n', 1e3*l, 1e3*l/v_nom);
ecrire('Bac fixe     : pic %.2f m/s^2 (analytique %.2f m/s^2, ecart %.2f %%)\n', ...
       max(abs(a0)), a0_th, 100*(max(abs(a0))/a0_th - 1));
ecrire('Bac suspendu : pic %.3f m/s^2, debattement max %.2f mm ; attenuation x%.0f\n', ...
       max(abs(acc)), 1e3*max(abs(rel)), max(abs(a0))/max(abs(acc)));
joint = 0.005;                                 % joint de carrelage de 5 mm de large (hypothese)
ecrire('Joint de carrelage de %.0f mm : la roue de %.0f mm ne descend que de %.3f mm\n', ...
       1e3*joint, 2e3*r, 1e3*(r - sqrt(r^2 - (joint/2)^2)));

%% Essai 2 : variations
ecrire('\n--- Essai 2 : hauteur de marche et vitesse (f_n = %.2f Hz, zeta = %.2f) ---\n', f_n, zeta);
ecrire('  h [mm]  v [m/s]  pic fixe [m/s^2]  pic suspendu [m/s^2]  debattement [mm]\n');
for h = [0.002 0.005 0.010]
    for v = [v_soins v_couloir]
        [~, ~, a0k, ak, rk] = reponse_marche(f_n, zeta, h, v, r, dt);
        ecrire('  %6.0f  %7.1f  %16.2f  %20.3f  %16.2f\n', 1e3*h, v, max(abs(a0k)), max(abs(ak)), 1e3*max(abs(rk)));
    end
end
ecrire('Influence de zeta (f_n = %.2f Hz, marche nominale) :\n', f_n);
for z = unique(round([0.1 0.3 zeta 0.7 1.0], 2))
    [~, ~, ~, ak, rk] = reponse_marche(f_n, z, h_nom, v_nom, r, dt);
    ecrire('  zeta = %.2f : pic %.3f m/s^2, debattement %.2f mm\n', z, max(abs(ak)), 1e3*max(abs(rk)));
end

%% Verification : transmissibilite simulee / analytique
f_test = [0.5 1 1.5 2 3 4 6 8 12];
T_sim = zeros(size(f_test));
for k = 1:numel(f_test)
    T_sim(k) = transmissibilite(f_test(k), f_n, zeta, dt);
end
err = abs(T_sim - T_th(f_test/f_n, zeta))./T_th(f_test/f_n, zeta);
ecrire('\n--- Verification : transmissibilite en regime harmonique ---\n');
ecrire('  f [Hz]: %s\n', sprintf('%7.2f', f_test));
ecrire('  simule: %s\n', sprintf('%7.3f', T_sim));
ecrire('  theor.: %s\n', sprintf('%7.3f', T_th(f_test/f_n, zeta)));
ecrire('Ecart relatif max : %.2e\n', max(err));
ecrire('Frequence de coupure (T = 1) : %.2f Hz\n', sqrt(2)*f_n);

%% Essai 3 : marche haute (limite)
h3 = 0.020;
[~, ~, a03, a3, r3] = reponse_marche(f_n, zeta, h3, v_nom, r, dt);
ecrire('\n--- Essai 3 : marche de %.0f mm a %.1f m/s ---\n', 1e3*h3, v_nom);
ecrire('Pic fixe %.1f m/s^2, pic suspendu %.2f m/s^2, debattement %.1f mm > course %.0f mm : butee atteinte\n', ...
       max(abs(a03)), max(abs(a3)), 1e3*max(abs(r3)), 1e3*course);

%% Essai 4 : masse du bac (meme ressort et meme amortisseur)
ecrire('\n--- Essai 4 : masse du bac (k = %.0f N/m, c = %.1f N.s/m), marche %.0f mm a %.1f m/s ---\n', k_s, c_s, 1e3*h_nom, v_nom);
ecrire('  m [kg]  f_n [Hz]  zeta  fleche [mm]  pic [m/s^2]  debattement [mm]\n');
for mk = [2 5 10 15 20]
    fk = sqrt(k_s/mk)/(2*pi); zk = c_s/(2*sqrt(k_s*mk));
    [~, ~, ~, ak, rk] = reponse_marche(fk, zk, h_nom, v_nom, r, dt);
    ecrire('  %6.0f  %8.2f  %4.2f  %11.1f  %11.2f  %16.2f\n', mk, fk, zk, 1e3*mk*g/k_s, max(abs(ak)), 1e3*max(abs(rk)));
end
fclose(fid);

%% Figure : reponse a la marche nominale et transmissibilite
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, 1e3*t, a0, 'Color', palette(9,:), 'LineWidth', 1.1, 'DisplayName', 'bac fixe');
plot(ax, 1e3*t, acc, 'Color', palette(1,:), 'LineWidth', 1.6, 'DisplayName', 'bac suspendu');
set(ax, 'YScale', 'linear'); xlim(ax, [0 400]);
xlabel(ax, 't [ms]'); ylabel(ax, 'a_z [m/s^2]');
title(ax, sprintf('(a) Marche de %.0f mm à %.0f m/s', 1e3*h_nom, v_nom), 'FontWeight', 'normal', 'FontSize', 9);
legend(ax, 'Location', 'northeast', 'Box', 'off');
ax = nexttile(tl); hold(ax, 'on');
ff = logspace(-1, log10(20), 400);
cz = arc_n(3);
zs = [0.1 zeta 1.0];
for q = 1:3
    plot(ax, ff, T_th(ff/f_n, zs(q)), 'Color', cz(q,:), 'LineWidth', 1.3, ...
         'DisplayName', sprintf('\\zeta = %.2f', zs(q)));
end
plot(ax, f_test, T_sim, 'ko', 'MarkerSize', 5, 'DisplayName', sprintf('simulé (\\zeta = %.2f)', zeta));
set(ax, 'XScale', 'log', 'YScale', 'log'); xlim(ax, [0.1 20]); ylim(ax, [0.05 10]);
xlabel(ax, 'f [Hz]'); ylabel(ax, '|T| [-]');
title(ax, strrep(sprintf('(b) Transmissibilité, f_n = %.2f Hz', f_n), '.', ','), 'FontWeight', 'normal', 'FontSize', 9);
legend(ax, 'Location', 'southwest', 'Box', 'off');
exporter_figure(fig, '31_suspension', 13.1, 4.9);   % taille d'impression (0,82 x 16 cm)

%% Fonctions locales
function [t, z0, a0, acc, rel, l] = reponse_marche(f_n, zeta, h, v, r, dt)
% Reponse du bac (base excitee) au franchissement d'une marche
l  = sqrt(2*r*h - h^2);                        % longueur de montee du centre de roue
T  = l/v;
t  = (0:dt:max(0.8, T + 6/f_n))';
z0 = h/2*(1 - cos(pi*min(t, T)/T));            % deplacement du chassis
dz0 = (t < T).*h/2*pi/T.*sin(pi*t/T);
a0 = (t < T).*h/2*(pi/T)^2.*cos(pi*t/T);       % acceleration du chassis = bac fixe
[acc, rel] = base_excitee(f_n, zeta, z0, dz0, dt);
end

function [acc, rel] = base_excitee(f_n, zeta, z0, dz0, dt)
% m z'' = -k (z - z0) - c (z' - z0'), discretisation exacte (bloqueur d'ordre 0)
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
% Amplitude d'acceleration du bac / amplitude d'acceleration du sol, en regime etabli
dtf = min(dt, 1/(200*f));
t = (0:dtf:30/f + 10/f_n)';
z0 = sin(2*pi*f*t); dz0 = 2*pi*f*cos(2*pi*f*t);
[acc, ~] = base_excitee(f_n, zeta, z0, dz0, dtf);
fin = t > t(end) - 5/f;
T = max(abs(acc(fin)))/(2*pi*f)^2;
end
