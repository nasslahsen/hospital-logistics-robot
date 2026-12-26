%% distance_arret.m
% Tache 5 : distance d'arret et dimensionnement des champs du lidar de securite
%   d_arret = v t_r + v^2 / (2 a_arret)          (reaction puis freinage)
%   champ de protection = d_arret + Z (tolerance de mesure)
%   champ de ralentissement : passer de v_couloir a v_soins en profil en S (a_max, j_max), puis champ de protection a v_soins
%   essai 1 : a plat et en descente de rampe, freins seuls (cas defavorable)
%   essai 2 : sensibilite au temps de reaction et a la deceleration
%   essai 3 : un frein defaillant
% Verification : arret simule pas a pas compare a la formule.
% Lancer depuis 03_matlab. Unites SI.

clear; close all;
run('parametres.m')
[palette, ~] = style_rapport();
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
fid = fopen(fullfile(dossier_notes, 'T5_resultats_arret.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Donnees (motorisation.m et fiches constructeurs)
t_lidar = 0.070;     % temps de reponse SICK nanoScan3 [s] (fiche 1100333)
t_cmd   = 0.080;     % traitement, commande et retombee du frein [s] (hypothese)
t_r     = t_lidar + t_cmd;
m_eq    = 141.6;     % masse equivalente [kg] (motorisation.m)
M_frein = 4.0;       % couple d'un frein BFK551 [N.m]
k_fr    = 0.90;      % couple de frein minimal retenu : -10 % (hypothese ; garniture et environnement, notice Kendrion 3.5)
% deceleration aux deux freins, couple minimal (1,02 et 0,57 m/s^2 au couple nominal)
a_plat  = (2*k_fr*M_frein/r + C_rr*m*g)/m_eq;
a_desc  = (2*k_fr*M_frein/r + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
Z       = 0.10;      % tolerance ajoutee au champ [m] : 65 mm sur la fiche SICK, arrondis par prudence
portee  = 3.0;       % portee du champ de protection du nanoScan3 [m]
L_robot = 0.70; l_robot = 0.70;   % encombrement du robot [m]

d_arret = @(v, a, tr) v.*tr + v.^2./(2*a);

%% Essai 1
ecrire('--- Essai 1 : distance d''arret (t_r = %.0f ms : lidar %.0f + commande et frein %.0f) ---\n', ...
       1e3*t_r, 1e3*t_lidar, 1e3*t_cmd);
ecrire('  v [m/s]  a plat [m]  descente [m]  champ de protection [m]\n');
for v = [v_soins v_couloir]
    ecrire('  %6.1f  %10.2f  %12.2f  %20.2f\n', v, d_arret(v, a_plat, t_r), d_arret(v, a_desc, t_r), ...
           d_arret(v, a_desc, t_r) + Z);
end
P_soins   = d_arret(v_soins, a_desc, t_r) + Z;
P_couloir = d_arret(v_couloir, a_desc, t_r) + Z;
% ralentissement de v_couloir a v_soins avec le profil en S du chapitre 3 (a_max, j_max) :
% duree dv/a_max + a_max/j_max, profil symetrique donc vitesse moyenne (v_couloir + v_soins)/2
T_ral = (v_couloir - v_soins)/a_max + a_max/j_max;
d_ral = (v_couloir + v_soins)/2*T_ral;
R_couloir = v_couloir*t_r + d_ral + P_soins;
R_trap = v_couloir*t_r + (v_couloir^2 - v_soins^2)/(2*a_max) + P_soins;
ecrire('Champ de ralentissement (1 -> 0,3 m/s en profil en S, %.2f s et %.2f m, puis protection) : %.2f m (%.2f m sans le jerk)\n', T_ral, d_ral, R_couloir, R_trap);
ecrire('Portee du champ de protection nanoScan3 : %.1f m ; marge a 1 m/s : %.2f m\n', portee, portee - P_couloir);
ecrire('Duree d''arret : %.2f s a 1 m/s, %.2f s a 0,3 m/s (descente)\n', t_r + v_couloir/a_desc, t_r + v_soins/a_desc);
v_lim = fzero(@(v) d_arret(v, a_desc, t_r) + Z - portee, 1.5);
ecrire('Vitesse maximale compatible avec la portee de %.0f m : %.2f m/s\n', portee, v_lim);

%% Essai 2 : sensibilite
ecrire('\n--- Essai 2 : champ de protection a 1 m/s [m] ---\n');
trs = [0.10 0.15 0.25 0.40]; as = [0.3 a_desc a_plat];
ecrire('  t_r [s] \\ a [m/s^2] %s\n', sprintf('%8.2f', as));
for tr = trs
    ecrire('  %8.2f            %s\n', tr, sprintf('%8.2f', d_arret(v_couloir, as, tr) + Z));
end

a_desc20 = (2*0.80*M_frein/r + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('Couple de frein -20 %% : a = %.2f m/s^2, champ de protection a 1 m/s %.2f m\n', a_desc20, d_arret(v_couloir, a_desc20, t_r) + Z);

%% Essai 3 : un frein defaillant
F_un = k_fr*M_frein/r;
a_un_plat = (F_un + C_rr*m*g)/m_eq;
a_un_desc = (F_un + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('\n--- Essai 3 : un seul frein ---\n');
ecrire('Deceleration : %.2f m/s^2 a plat, %.3f m/s^2 en descente\n', a_un_plat, a_un_desc);
ecrire('Distance d''arret en descente : %.2f m a 1 m/s, %.2f m a 0,3 m/s\n', ...
       d_arret(v_couloir, a_un_desc, t_r), d_arret(v_soins, a_un_desc, t_r));
ecrire('Distance d''arret a plat : %.2f m a 0,3 m/s, champ de protection %.2f m\n', ...
       d_arret(v_soins, a_un_plat, t_r), d_arret(v_soins, a_un_plat, t_r) + Z);

%% Essai 4 : bumper (dernier recours) : il declenche l'arret au contact, sa course
% d'ecrasement doit couvrir toute la distance d'arret (a plat : les zones de soins sont de plain-pied)
ecrire('\n--- Essai 4 : course d''ecrasement du bumper (arret a plat) ---\n');
for vb = [0.2 0.3 0.5 1.0]
    ecrire('  v = %.1f m/s : course necessaire %.0f mm\n', vb, 1e3*d_arret(vb, a_plat, t_r));
end
c_b = 0.10;                                      % course retenue [m]
v_bmax = fzero(@(v) d_arret(v, a_plat, t_r) - c_b, 0.3);
ecrire('Course de %.0f mm : bumper efficace seul jusqu''a %.2f m/s\n', 1e3*c_b, v_bmax);
v_bdesc = fzero(@(v) d_arret(v, a_desc, t_r) - c_b, 0.3);
ecrire('  en descente de rampe : jusqu''a %.2f m/s\n', v_bdesc);

%% Verification : arret simule
dt = 1e-4; x = 0; v = v_couloir; t = 0;
while v > 0
    a = (t >= t_r)*a_desc;
    x = x + v*dt - 0.5*a*dt^2*(v > a*dt);
    v = v - a*dt; t = t + dt;
end
ecrire('\n--- Verification ---\nArret simule : %.4f m en %.3f s ; formule %.4f m (ecart %.1e m)\n', ...
       x, t, d_arret(v_couloir, a_desc, t_r), abs(x - d_arret(v_couloir, a_desc, t_r)));
fclose(fid);

%% Figure 50
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
vv = linspace(0, 1.6, 200);
plot(ax, vv, d_arret(vv, a_plat, t_r) + Z, 'Color', palette(2,:), 'LineWidth', 1.5, 'DisplayName', 'à plat');
plot(ax, vv, d_arret(vv, a_desc, t_r) + Z, 'Color', palette(1,:), 'LineWidth', 1.5, 'DisplayName', 'descente');
plot(ax, vv, d_arret(vv, a_un_desc, t_r) + Z, '--', 'Color', palette(5,:), 'LineWidth', 1.2, 'DisplayName', 'descente, un seul frein');
yline(ax, portee, ':', 'Color', palette(9,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax, 1.58, portee + 0.22, 'portée 3 m', 'FontSize', 7, 'Color', palette(9,:), 'HorizontalAlignment', 'right');
xline(ax, [v_soins v_couloir], ':', 'Color', palette(9,:), 'HandleVisibility', 'off');
xlabel(ax, 'vitesse [m/s]'); ylabel(ax, 'champ de protection [m]');
xlim(ax, [0 1.6]); ylim(ax, [0 4]);
lg = legend(ax, 'Location', 'southoutside', 'Box', 'off', 'NumColumns', 1); lg.ItemTokenSize = [14 8];
title(ax, '(a) Distance d''arrêt et tolérance', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal');
marge = 0.15;  % debord lateral des champs [m] : un coin du robot balaie 0,145 m en pivotant
yc = [-1 -1 1 1]*(l_robot/2 + marge);
patch(ax, [0 R_couloir R_couloir 0] + L_robot/2, yc, palette(3,:), 'FaceAlpha', 0.20, 'EdgeColor', palette(3,:), ...
      'DisplayName', strrep(sprintf('ralentissement (%.2f m)', R_couloir), '.', ','));
patch(ax, [0 P_couloir P_couloir 0] + L_robot/2, yc, palette(5,:), 'FaceAlpha', 0.35, 'EdgeColor', palette(5,:), ...
      'DisplayName', strrep(sprintf('protection à 1 m/s (%.2f m)', P_couloir), '.', ','));
patch(ax, [0 P_soins P_soins 0] + L_robot/2, yc, palette(5,:), 'FaceAlpha', 0.8, 'EdgeColor', palette(5,:), ...
      'DisplayName', strrep(sprintf('protection à 0.3 m/s (%.2f m)', P_soins), '.', ','));
patch(ax, [-1 1 1 -1]*L_robot/2, [-1 -1 1 1]*l_robot/2, palette(9,:), 'EdgeColor', 'none', 'HandleVisibility', 'off');
text(ax, 0, 0, 'robot \rightarrow', 'Color', 'w', 'FontSize', 8, 'HorizontalAlignment', 'center');
xlim(ax, [-0.5 2.8]); ylim(ax, [-0.9 0.9]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
lg = legend(ax, 'Location', 'southoutside', 'Box', 'off', 'NumColumns', 1); lg.ItemTokenSize = [14 8];
title(ax, '(b) Champs du lidar avant, vue de dessus', 'FontWeight', 'normal', 'FontSize', 8);
exporter_figure(fig, '50_distance-arret', 12.8, 6.0);   % taille d'impression (0,80 x 16 cm)
