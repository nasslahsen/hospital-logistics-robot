%% bilan_thermique.m
% Tache 6 : maintien du conteneur isotherme entre 2 et 8 degC pendant 45 min
% Modele a une capacite : C dT/dt = U A (T_ext - T) + pertes aux ouvertures
%   C : accumulateurs de froid (gel aqueux, chaleur sensible) + contenu
%   U = lambda / e (mousse PIR), A = surface moyenne des parois
%   ouverture : renouvellement de l'air interieur
%   essai 1 : conteneur retenu, T_ext = 30 degC, 6 ouvertures
%   essai 2 : sensibilite a T_ext et a l'epaisseur d'isolant
%   essai 3 : autonomie maximale (temps pour atteindre 8 degC)
% Verification : simulation sans ouverture comparee a la solution exponentielle exacte.
% Lancer depuis 03_matlab. Unites SI.

clear; close all;
run('parametres.m')
[palette, ~] = style_rapport();
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
fid = fopen(fullfile(dossier_notes, 'T6_resultats_thermique.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

% Hypotheses et donnees
Li = 0.40; li = 0.30; hi = 0.25;   % volume utile interieur [m] (hypothese : 4 portoirs de tubes)
e      = 0.040;   % epaisseur de mousse [m]
lambda = 0.022;   % conductivite PIR declaree selon EN 13165 [W/(m.K)]
rho_m  = 40;      % masse volumique de la mousse [kg/m^3]
m_gel  = 2.0;     % accumulateurs de froid [kg] (hypothese)
cp_eau = 4186;    % capacite thermique massique de l'eau [J/(kg.K)]
m_ech  = 1.0;     % tubes et portoirs [kg] (hypothese)
cp_ech = 3000;    % capacite moyenne tubes + portoirs [J/(kg.K)] (hypothese)
m_coque = 2.0;    % coque rigide polypropylene et couvercle [kg] (hypothese)
T0     = 3;       % temperature de depart (accumulateurs sortis d'un refrigerateur de laboratoire) [degC]
T_ext_n = T_ext;  % couloir non climatise en ete (parametres.m)
n_ouv  = 6;       % ouvertures du couvercle pendant le trajet (hypothese)
rho_air = 1.2; cp_air = 1005;

geo = @(e) deal(2*(Li*li + Li*hi + li*hi), ...
               2*((Li+2*e)*(li+2*e) + (Li+2*e)*(hi+2*e) + (li+2*e)*(hi+2*e)));
[A_int, A_ext] = geo(e);
A  = (A_int + A_ext)/2;
UA = lambda/e*A;
C  = m_gel*cp_eau + m_ech*cp_ech;
V_air = Li*li*hi;
E_ouv = rho_air*cp_air*V_air;                  % energie par ouverture, par kelvin d'ecart [J/K]
V_mousse = (Li+2*e)*(li+2*e)*(hi+2*e) - V_air;
m_cont = m_coque + rho_m*V_mousse + m_gel;
ecrire('--- Conteneur ---\n');
ecrire('Interieur %.0f x %.0f x %.0f cm (%.0f L), mousse PIR %.0f mm, A moyenne %.3f m^2, UA = %.3f W/K\n', ...
       100*Li, 100*li, 100*hi, 1e3*V_air, 1e3*e, A, UA);
ecrire('Capacite thermique C = %.0f J/K (gel %.1f kg, contenu %.1f kg) ; constante de temps C/UA = %.1f h\n', ...
       C, m_gel, m_ech, C/UA/3600);
ecrire('Masse du conteneur equipe : %.2f kg (coque %.1f, mousse %.2f, gel %.1f)\n', m_cont, m_coque, rho_m*V_mousse, m_gel);

%% Essai 1
[~, T] = simuler(C, UA, E_ouv, T0, T_ext_n, n_ouv, t_froid);
ecrire('\n--- Essai 1 : T_ext = %.0f degC, %d ouvertures, %.0f min ---\n', T_ext_n, n_ouv, t_froid/60);
ecrire('Temperature finale %.2f degC (limite %.0f) ; marge %.2f K\n', T(end), T_max, T_max - T(end));
Q_par = UA*(T_ext_n - mean(T))*t_froid; Q_ouv = n_ouv*E_ouv*(T_ext_n - mean(T));
ecrire('Chaleur entree : parois %.1f kJ, ouvertures %.1f kJ (%.0f %%)\n', Q_par/1e3, Q_ouv/1e3, 100*Q_ouv/(Q_par + Q_ouv));
ecrire('Flux moyen par les parois : %.2f W\n', Q_par/t_froid);

%% Essai 2
ecrire('\n--- Essai 2 : temperature apres 45 min [degC] ---\n');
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
ecrire('Masse de gel minimale (e = 40 mm, %.0f degC) : %.2f kg\n', T_ext_n, m_min);

%% Essai 3 : autonomie
[t3, T3] = simuler(C, UA, E_ouv, T0, T_ext_n, 4*n_ouv, 4*3600);
k8 = find(T3 >= T_max, 1);
ecrire('\n--- Essai 3 : autonomie ---\n');
ecrire('8 degC atteints apres %.0f min a %.0f degC (une ouverture toutes les 9,6 min)\n', t3(k8)/60, T_ext_n);

%% Verification : sans ouverture, solution exacte T = T_ext - (T_ext - T0) exp(-t UA/C)
[tv, Tv] = simuler(C, UA, E_ouv, T0, T_ext_n, 0, t_froid);
T_ex = T_ext_n - (T_ext_n - T0)*exp(-tv*UA/C);
ecrire('\n--- Verification ---\nEcart max simulation / solution exacte : %.1e K\n', max(abs(Tv - T_ex)));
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
    plot(ax, tk/60, Tk, 'Color', palette(k,:), 'LineWidth', lw, 'DisplayName', sprintf('couloir à %d °C', Tes(k)));
end
xlabel(ax, 't [min]'); ylabel(ax, 'température intérieure [°C]');
xlim(ax, [0 45]); ylim(ax, [0 12]);
lg = legend(ax, 'Location', 'northwest', 'Box', 'off', 'NumColumns', 2); lg.ItemTokenSize = [10 8];
title(ax, '(a) Trajet de 45 min, isolant de 40 mm', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on');
for i = 1:numel(es)
    plot(ax, Tes, Tf(i,:), '-o', 'Color', palette(i,:), 'LineWidth', 1.3, 'MarkerSize', 4, ...
         'MarkerFaceColor', palette(i,:), 'DisplayName', sprintf('%d mm', round(1e3*es(i))));
end
yline(ax, T_max, '--', 'Color', palette(5,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlabel(ax, 'température du couloir [°C]'); ylabel(ax, 'après 45 min [°C]');
xlim(ax, [25 40]); ylim(ax, [3 13]);
lg = legend(ax, 'Location', 'northwest', 'Box', 'off', 'NumColumns', 2); lg.ItemTokenSize = [10 8];
title(ax, '(b) Effet de l''épaisseur d''isolant', 'FontWeight', 'normal', 'FontSize', 8);
exporter_figure(fig, '60_bilan-thermique', 12.2, 4.6);   % taille d'impression (0,76 x 16 cm)

%% Fonctions locales
function [t, T] = simuler(C, UA, E_ouv, T0, T_ext, n_ouv, duree)
% Integration exacte entre ouvertures ; chaque ouverture remplace l'air interieur par l'air du couloir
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
