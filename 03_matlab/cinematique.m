%% cinematique.m
% Tache 2 (partie 1) : modele cinematique du robot a entrainement differentiel
% - modele direct  : (wd, wg) -> (v, w)
% - modele inverse : (v, w)   -> (wd, wg)
% - contrainte de non-holonomie
% - verification : trajectoire simulee comparee a la solution analytique (cercle)
% Robotique biomedicale, Pr. El Hansali, 2026-2027 - O. Nasslahsen
%
% Lancer depuis 03_matlab. Unites SI, angles en radians.

clear; close all; clc;
run('parametres.m')
addpath(fullfile('..', '06_rapport-final', 'figures', 'scripts', 'matlab'));   % um6ss_style, um6ss_commas du modele
% Palette A++ : teintes UM6SS plus vives. arc = ordre du spectre (bleu,
% sarcelle, vert, jaune, orange, corail, violet) ; palette = ordre des roles
% (bleu, vert, orange, violet, corail, sarcelle, mauve, taupe, gris, jaune).
arc = [0.227 0.435 0.753; 0.176 0.690 0.710; 0.302 0.682 0.431; 0.949 0.710 0.188;
       0.949 0.529 0.231; 0.902 0.361 0.353; 0.525 0.408 0.761];
palette = [arc([1 3 5 7 6 2],:); 0.690 0.482 0.596; 0.561 0.482 0.416; 0.506 0.522 0.533; arc(4,:)];
arc_n = @(n) arc(round(linspace(1, size(arc,1), n)),:);   % n couleurs espacees dans le spectre
police = 'Times New Roman';                        % serif la plus proche de Latin Modern installee
for cand = {'Latin Modern Roman', 'LM Roman 10', 'CMU Serif', 'Cambria'}
    if any(strcmpi(listfonts, cand{1})), police = cand{1}; break; end
end
set(groot, 'defaultAxesColorOrder', palette, 'defaultAxesFontName', police, 'defaultTextFontName', police);

dossier_fig   = fullfile('..', '05_ma-partie_T1-T2', 'figures');
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
if ~exist(dossier_fig, 'dir');   mkdir(dossier_fig);   end
if ~exist(dossier_notes, 'dir'); mkdir(dossier_notes); end

%% 1. Matrices des modeles direct et inverse
% v = r/2 (wd + wg)      w = r/b (wd - wg)
J_dir = [ r/2,  r/2 ;
          r/b, -r/b ];
J_inv_analytique = [ 1/r,  b/(2*r) ;
                     1/r, -b/(2*r) ];

err_inverse  = norm(inv(J_dir) - J_inv_analytique);
err_identite = norm(J_dir*J_inv_analytique - eye(2));
fprintf('--- Modeles direct et inverse ---\n');
fprintf('det(J_dir) = %.4e (non nul : modele inversible)\n', det(J_dir));
fprintf('||inv(J_dir) - J_inv analytique|| = %.2e\n', err_inverse);
fprintf('||J_dir * J_inv - I||               = %.2e\n', err_identite);

%% 2. Vitesses de roues aux points de fonctionnement de l'enonce
cas = { 'Couloir, ligne droite',   v_couloir, 0 ;
        'Zone de soins, droite',   v_soins,   0 ;
        'Rotation sur place',      0,         0.5 ;
        'Virage R = 2 m, couloir', v_couloir, v_couloir/2 };
fprintf('\n--- Vitesses de roues (modele inverse) ---\n');
fprintf('%-26s %6s %7s %9s %9s %9s\n', 'Cas', 'v', 'w', 'wd', 'wg', 'Nd');
fprintf('%-26s %6s %7s %9s %9s %9s\n', '', '[m/s]', '[rad/s]', '[rad/s]', '[rad/s]', '[tr/min]');
tab_cas = zeros(size(cas,1), 4);
for k = 1:size(cas,1)
    q = J_inv_analytique*[cas{k,2}; cas{k,3}];
    tab_cas(k,:) = [cas{k,2}, cas{k,3}, q(1), q(2)];
    fprintf('%-26s %6.2f %7.2f %9.3f %9.3f %9.1f\n', cas{k,1}, cas{k,2}, cas{k,3}, q(1), q(2), q(1)*60/(2*pi));
end
w_roue_max = v_couloir/r;           % vitesse de roue en ligne droite a 1 m/s
fprintf('Vitesse de roue a v_couloir : %.2f rad/s = %.1f tr/min (donnee pour T4)\n', ...
        w_roue_max, w_roue_max*60/(2*pi));

%% 3. Verification : vitesses de roues constantes -> arc de cercle
% Solution analytique : rayon R = v/w = (b/2)(wd+wg)/(wd-wg), centre (0, R)
wd = 12; wg = 10;                   % [rad/s], cas test
q  = J_dir*[wd; wg];  v = q(1); w = q(2);
R_analytique = v/w;
dt = 0.01; T = 2*pi/abs(w);         % un tour complet
[t, X] = simuler_roues(@(t) [wd; wg], [0;0;0], T, dt, r, r, b);

dist_centre = hypot(X(1,:), X(2,:) - R_analytique);
err_cercle  = abs(dist_centre - R_analytique);
fprintf('\n--- Verification analytique / simule (wd = %g, wg = %g rad/s) ---\n', wd, wg);
fprintf('v = %.4f m/s, w = %.4f rad/s, R analytique = %.4f m\n', v, w, R_analytique);
fprintf('Ecart max au cercle analytique sur un tour : %.2e m\n', max(err_cercle));

% Meme test avec une integration d'Euler explicite, pour montrer l'effet du schema
X_e = zeros(3, numel(t));
for k = 1:numel(t)-1
    X_e(:,k+1) = X_e(:,k) + dt*[v*cos(X_e(3,k)); v*sin(X_e(3,k)); w];
end
err_euler = abs(hypot(X_e(1,:), X_e(2,:) - R_analytique) - R_analytique);
fprintf('Meme test, Euler explicite dt = %.2f s : ecart max = %.2e m\n', dt, max(err_euler));

%% 4. Contrainte de non-holonomie : vitesse laterale nulle
% -xdot sin(theta) + ydot cos(theta) = 0
xdot = gradient(X(1,:), dt); ydot = gradient(X(2,:), dt);
v_lat = -xdot.*sin(X(3,:)) + ydot.*cos(X(3,:));
v_lon =  xdot.*cos(X(3,:)) + ydot.*sin(X(3,:));
fprintf('\n--- Non-holonomie ---\n');
fprintf('max |vitesse laterale| = %.2e m/s, vitesse longitudinale moyenne = %.4f m/s\n', ...
        max(abs(v_lat(2:end-1))), mean(v_lon(2:end-1)));

%% 5. Figure : trois mouvements types avec le cap du robot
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
title('(a) Vitesses de roues constantes pendant 3 s', 'FontWeight','normal', 'FontSize', 9);
legend('Location','southoutside', 'Box', 'off');

ax = nexttile; um6ss_style(ax); hold on;
plot(t, v_lon, 'Color', couleurs(1,:), 'LineWidth', 1.4, 'DisplayName', 'vitesse longitudinale');
plot(t, v_lat, 'Color', couleurs(3,:), 'LineWidth', 1.4, 'DisplayName', 'vitesse latérale');
xlabel('t [s]'); ylabel('vitesse [m/s]');
title('(b) Arc \omega_d = 12, \omega_g = 10 rad/s', 'FontWeight','normal', 'FontSize', 9);
legend('Location','east', 'Box', 'off'); ylim([-0.2 1.0]); yticks(-0.2:0.2:1.0);

set(fig, 'Units', 'centimeters'); fig.Position(3:4) = [16 7.5];
for a = findobj(fig, 'Type', 'axes')', um6ss_commas(a); end
for lg = findobj(fig, 'Type', 'legend')', lg.String = strrep(lg.String, '.', ','); lg.FontName = police; end
exportgraphics(fig, fullfile('..', '06_rapport-final', 'figures', '22_cinematique-mouvements.pdf'), ...
               'ContentType', 'vector', 'BackgroundColor', 'white');

%% 6. Resultats pour le rapport
fid = fopen(fullfile(dossier_notes, 'T2_resultats_cinematique.txt'), 'w');
fprintf(fid, 'det_J_dir = %.6e\n', det(J_dir));
fprintf(fid, 'err_identite = %.3e\n', err_identite);
for k = 1:size(cas,1)
    fprintf(fid, 'cas %-26s v=%.2f w=%.2f wd=%.3f wg=%.3f rad/s\n', cas{k,1}, tab_cas(k,:));
end
fprintf(fid, 'w_roue_couloir = %.4f rad/s (%.2f tr/min)\n', w_roue_max, w_roue_max*60/(2*pi));
fprintf(fid, 'test wd=%g wg=%g rad/s ; v = %.4f m/s ; w = %.4f rad/s ; R = %.4f m\n', wd, wg, v, w, R_analytique);
fprintf(fid, 'err_cercle_max_exact = %.3e m\n', max(err_cercle));
fprintf(fid, 'err_cercle_max_euler = %.3e m\n', max(err_euler));
fprintf(fid, 'v_lat_max = %.3e m/s\n', max(abs(v_lat(2:end-1))));
fclose(fid);
fprintf('\nFigure et resultats ecrits.\n');

%% Fonctions locales
function [t, X] = simuler_roues(f_roues, X0, T, dt, r_d, r_g, b)
% Integre le modele cinematique sur [0, T]. f_roues(t) renvoie [wd; wg].
% r_d, r_g : rayons reels des roues (egaux sauf pour l'etude de derive).
% Integration exacte de l'arc sur chaque pas (vitesses constantes sur dt).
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
% Un pas d'integration exacte du modele unicycle (arc de cercle ou segment)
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
% Virgule decimale sur les graduations et dans les legendes (convention francaise)
    drawnow;
    for ax = findall(fig, 'Type', 'axes')'
        ax.XTickLabel = strrep(ax.XTickLabel, '.', ',');
        ax.YTickLabel = strrep(ax.YTickLabel, '.', ',');
    end
    for lg = findall(fig, 'Type', 'legend')'
        lg.String = strrep(lg.String, '.', ',');
    end
end
