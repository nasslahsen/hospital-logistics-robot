%% motorisation.m
% Tache 4 : dimensionnement de la motorisation d'une roue motrice
% Effort a la roue = roulement + pente + acceleration (masse et inerties ramenees).
%   essai 1 : quatre cas de fonctionnement en pleine charge, a 1 m/s
%   essai 2 : sensibilite a C_rr et a la pente
%   essai 3 : maintien a l'arret sur la rampe (frein) et deceleration possible au frein
% Verification : acceleration retrouvee par une simulation du demarrage en rampe.
% Composants (catalogues constructeurs, valeurs relevees le 10/12/2026) :
%   moteur    maxon EC 45 flat 70 W, 24 V, 651614
%   reducteur maxon GP 42 C 36:1, 2 etages, 260552
%   codeur    maxon MILE 1024 CPT, 2 voies, 673026 (ex-613320)
%   frein     Kendrion INTORQ BFK551 taille 05, 24 V, 4 Nm, monte sur l'arbre de roue
% Lancer depuis 03_matlab. Unites SI.

clear; close all;
run('parametres.m')
[palette, ~] = style_rapport();
dossier_notes = fullfile('..', '05_ma-partie_T1-T2', 'notes');
fid = fopen(fullfile(dossier_notes, 'T4_resultats_motorisation.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

%% Catalogue
mot.n0   = 5600;      % vitesse a vide [tr/min]
mot.Mn   = 0.134;     % couple nominal (continu max) [N.m]
mot.Mb   = 1.690;     % couple de demarrage [N.m]
mot.nN   = 4750;      % vitesse au couple nominal [tr/min]
mot.grad = (mot.n0 - mot.nN)/(1e3*mot.Mn);   % droite passant par le point nominal [tr/min par mN.m]
                      % (6,34 ; la pente de la fiche, 3,35, donnerait 5151 tr/min a M_N au lieu de 4750)
mot.kt   = 0.0404;    % constante de couple [N.m/A]
mot.In   = 3.29;      % courant nominal [A]
mot.J    = 181e-7;    % inertie du rotor [kg.m^2]
red.i    = 36;        % rapport de reduction
red.eta  = 0.81;      % rendement max
red.Mc   = 7.5;       % couple continu max en sortie [N.m]
red.Mi   = 11.3;      % couple intermittent max en sortie [N.m]
red.J    = 5e-7;      % inertie ramenee a l'entree [kg.m^2]
red.nmax = 8000;      % vitesse d'entree max [tr/min]
cod.CPT  = 1024;      % impulsions par tour et par voie
frein.M  = 4.0;       % couple du frein (dynamique, M2) [N.m]
J_roue   = 0.5*1.0*r^2;  % roue pleine de 1 kg (hypothese) [kg.m^2]

%% Masse equivalente (translation + rotation des deux chaines)
J_ch  = (mot.J + red.J)*red.i^2/red.eta + J_roue;    % inertie ramenee a une roue
m_eq  = m + n_roues_motrices*J_ch/r^2;
ecrire('--- Masse equivalente ---\n');
ecrire('m = %.0f kg ; inertie ramenee par roue %.4f kg.m^2 ; m_eq = %.1f kg (+%.1f %%)\n', ...
       m, J_ch, m_eq, 100*(m_eq/m - 1));

%% Essai 1 : cas de fonctionnement
noms   = {'couloir, 1 m/s', 'acceleration a plat', 'rampe, 1 m/s', 'demarrage en rampe'};
pentes = [0 0 pente pente];
accs   = [0 a_max 0 a_max];
w_roue = v_couloir/r;
n_mot  = w_roue*red.i*60/(2*pi);
ecrire('\n--- Essai 1 : cas de fonctionnement (pleine charge, m = %.0f kg, C_rr = %.3f) ---\n', m, C_rr);
ecrire('Vitesse a 1 m/s : roue %.2f rad/s (%.1f tr/min), moteur %.0f tr/min\n', w_roue, w_roue*60/(2*pi), n_mot);
ecrire('  cas                     F_roul  F_pente  F_acc  F_tot [N]  C_roue [N.m]  C_mot [mN.m]  P_roue [W]\n');
F = zeros(4, 3); C_mot = zeros(4,1); C_roue = C_mot;
for k = 1:4
    th = atan(pentes(k));
    F(k,:) = [C_rr*m*g*cos(th), m*g*sin(th), m_eq*accs(k)];
    C_roue(k) = sum(F(k,:))*r/n_roues_motrices;
    C_mot(k)  = C_roue(k)/(red.i*red.eta);
    ecrire('  %-22s  %6.1f  %7.1f  %5.1f  %9.1f  %12.2f  %12.0f  %10.1f\n', noms{k}, F(k,:), sum(F(k,:)), ...
           C_roue(k), 1e3*C_mot(k), C_roue(k)*w_roue);
end
n_dispo = @(M) mot.n0 - mot.grad*1e3*M;        % caracteristique a 24 V [tr/min]
ecrire('Couple continu (rampe a 1 m/s) : %.0f mN.m = %.0f %% du nominal moteur (%.0f mN.m)\n', ...
       1e3*C_mot(3), 100*C_mot(3)/mot.Mn, 1e3*mot.Mn);
ecrire('Couple de pointe (demarrage en rampe) : %.0f mN.m = %.2f x nominal, %.0f %% du couple de demarrage\n', ...
       1e3*C_mot(4), C_mot(4)/mot.Mn, 100*C_mot(4)/mot.Mb);
ecrire('Courant : continu %.2f A, pointe %.1f A (nominal %.2f A)\n', C_mot(3)/mot.kt, C_mot(4)/mot.kt, mot.In);
ecrire('Vitesse possible a 24 V sous le couple de pointe : %.0f tr/min (besoin %.0f) ; reserve %.0f %%\n', ...
       n_dispo(C_mot(4)), n_mot, 100*(n_dispo(C_mot(4))/n_mot - 1));
ecrire('Vitesse possible a 24 V en montee etablie : %.0f tr/min ; reserve %.0f %%\n', n_dispo(C_mot(3)), 100*(n_dispo(C_mot(3))/n_mot - 1));
% Demarrage en rampe avec le profil en S : l'acceleration baisse des v_s = v_max - a_max^2/(2 j_max)
v_s  = v_couloir - a_max^2/(2*j_max);
v_p  = linspace(v_s, v_couloir, 1000);
M_p  = C_mot(3) + (C_mot(4) - C_mot(3))*sqrt(2*j_max*(v_couloir - v_p))/a_max;
res  = min(n_dispo(M_p) - n_mot*v_p/v_couloir);
ecrire('Profil en S : couple de pointe jusqu''a %.2f m/s, soit %.0f tr/min ; reserve minimale en fin de profil %.0f tr/min\n', ...
       v_s, n_mot*v_s/v_couloir, res);
ecrire('Couple max sous lequel 1 m/s reste atteignable a 24 V : %.0f mN.m\n', (mot.n0 - n_mot)/mot.grad);
ecrire('Reducteur : sortie %.2f N.m en pointe (intermittent %.1f, continu %.1f), entree %.0f tr/min (max %.0f)\n', ...
       C_roue(4), red.Mi, red.Mc, n_mot, red.nmax);
ecrire('Puissance mecanique par roue : continue %.1f W, pointe %.1f W ; electrique de pointe approx. %.0f W\n', ...
       C_roue(3)*w_roue, C_roue(4)*w_roue, C_roue(4)*w_roue/(red.eta*0.85));
ecrire('Codeur : %d CPT x 4 x %d = %d impulsions par tour de roue, soit %.1f micrometres a la roue\n', ...
       cod.CPT, red.i, 4*cod.CPT*red.i, 1e6*2*pi*r/(4*cod.CPT*red.i));

% Plage de rapports admissible : couple continu <= nominal, et montee de la rampe a 1 m/s
i_min = C_roue(3)/(red.eta*mot.Mn);
i_max = fzero(@(i) w_roue*i*60/(2*pi) - n_dispo(C_roue(3)/(i*red.eta)), 38);
ecrire('Rapport admissible : %.1f <= i <= %.1f (retenu %d)\n', i_min, i_max, red.i);

%% Essai 2 : sensibilite
ecrire('\n--- Essai 2 : couple moteur de pointe (demarrage en rampe) selon C_rr et la pente [mN.m] ---\n');
Crr_t = [0.015 0.03 0.06]; p_t = [0.05 0.08 0.10];
ecrire('  C_rr \\ pente  %s\n', sprintf('%9.0f %%', 100*p_t));
for i = 1:numel(Crr_t)
    th = atan(p_t);
    Ft = Crr_t(i)*m*g*cos(th) + m*g*sin(th) + m_eq*a_max;
    ecrire('  %12.3f  %s\n', Crr_t(i), sprintf('%11.0f', 1e3*Ft*r/n_roues_motrices/(red.i*red.eta)));
end
th = atan(p_t);
C_cont_p = (C_rr*m*g*cos(th) + m*g*sin(th))*r/n_roues_motrices/(red.i*red.eta);
ecrire('Couple continu en rampe a 1 m/s : %s mN.m (nominal %.0f)\n', sprintf('%6.0f', 1e3*C_cont_p), 1e3*mot.Mn);
p_lim = fzero(@(p) (C_rr*m*g*cos(atan(p)) + m*g*sin(atan(p)))*r/n_roues_motrices/(red.i*red.eta) - mot.Mn, 0.05);
ecrire('Pente maximale tenue en continu a 1 m/s : %.1f %%\n', 100*p_lim);
Cr2 = 0.06; th5 = atan(pente);
C_rug = (Cr2*m*g*cos(th5) + m*g*sin(th5))*r/n_roues_motrices/(red.i*red.eta);
p_rug = fzero(@(p) (Cr2*m*g*cos(atan(p)) + m*g*sin(atan(p)))*r/n_roues_motrices/(red.i*red.eta) - mot.Mn, 0.03);
ecrire('C_rr 0,06, rampe %.0f %% a 1 m/s : %.0f mN.m continu (%.0f %% du nominal, %.2f A) ; pente tenue en continu %.1f %%\n', ...
       100*pente, 1e3*C_rug, 100*C_rug/mot.Mn, C_rug/mot.kt + 0.27, 100*p_rug);
k_s = C_rug/mot.Mn; tau_b = 43.1;            % constante thermique du bobinage [s] (fiche)
k_i = (C_rug/mot.kt + 0.27)/3.29;            % rapport des courants (courant a vide compris, I_N = 3,29 A)
ecrire('Duree de montee admise (bobinage froid) : %.0f s au rapport des couples (%.0f %%), %.0f s au rapport des courants (%.0f %%)\n', ...
       tau_b*log(k_s^2/(k_s^2-1)), 100*k_s, tau_b*log(k_i^2/(k_i^2-1)), 100*k_i);

%% Essai 3 : frein
M_maint = m*g*sin(theta)*r/n_roues_motrices;   % sans l'aide du roulement (cas defavorable)
ecrire('\n--- Essai 3 : frein Kendrion INTORQ BFK551-05 (%.1f N.m par roue) ---\n', frein.M);
ecrire('Couple de maintien en rampe %.0f %% a pleine charge : %.2f N.m par roue ; coefficient de securite %.2f\n', ...
       100*pente, M_maint, frein.M/M_maint);
ecrire('Un seul frein sur deux : %.2f N.m disponibles pour %.2f N.m necessaires\n', frein.M, n_roues_motrices*M_maint);
p_max_frein = tan(asin(min(1, n_roues_motrices*frein.M/(r*m*g))));
ecrire('Pente maximale tenue par les deux freins : %.1f %%\n', 100*p_max_frein);
F_frein = n_roues_motrices*frein.M/r;
a_plat  = (F_frein + C_rr*m*g)/m_eq;
a_desc  = (F_frein + C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq;
ecrire('Deceleration au frein seul : %.2f m/s^2 a plat, %.2f m/s^2 en descente de rampe\n', a_plat, a_desc);

%% Essai 4 : verifications complementaires (fiches Kendrion BFK551 et maxon)
ecrire('\n--- Essai 4 : verifications complementaires ---\n');
% 4a. Tension minimale pour finir le demarrage en rampe a 1 m/s, et vitesse de montee si la tension baisse
kn = mot.n0/24;                                     % constante de vitesse [tr/min/V]
v_U = @(U) (n_dispo(C_mot(3)) - kn*(24 - U))*2*pi/60/red.i*r;
ecrire('Tension minimale aux bornes : %.1f V (demarrage avec profil en S) ; montee etablie a 21 V : %.2f m/s, a 20 V : %.2f m/s\n', ...
       24 - res/kn, v_U(21), v_U(20));
% 4b. Echauffement : rendement degrade et couple efficace sur la mission
eta_bas = 0.75;
C_rampe_bas = C_mot(3)*red.eta/eta_bas;
T2 = load(fullfile(dossier_notes, 'T2_resultats.mat'), 'S1');
C_mis = abs(C_rr*m*g + m_eq*T2.S1.alon)*r/n_roues_motrices/(red.i*eta_bas);
C_rms = sqrt(mean(C_mis.^2)); T_mis = T2.S1.t(end);
L_rampe_max = v_couloir*T_mis*(mot.Mn^2 - C_rms^2)/(C_rampe_bas^2 - mot.Mn^2);
ecrire('Rendement %.2f : couple en rampe %.0f mN.m (%.0f %% du nominal)\n', eta_bas, 1e3*C_rampe_bas, 100*C_rampe_bas/mot.Mn);
ecrire('Couple efficace sur la mission a plat (%.0f s) : %.0f mN.m (%.0f %% du nominal) ; rampe admissible en plus : %.0f m\n', ...
       T_mis, 1e3*C_rms, 100*C_rms/mot.Mn, L_rampe_max);
% 4c. Adherence : roues motrices portant une fraction f_mot du poids (hypothese)
f_mot = 0.5;
N_mot = f_mot*m*g*cos(theta);
F_frein_tot = n_roues_motrices*frein.M/r;
ecrire('Adherence (roues motrices a %.0f %% du poids) : mu >= %.2f en traction (demarrage en rampe), %.2f au freinage\n', ...
       100*f_mot, sum(F(4,:))/N_mot, F_frein_tot/N_mot);
% 4e. Stabilite : centre de gravite au-dessus de l'essieu (hypothese), appuis en losange (modele de simulation)
h_G = 0.50; x_f = 0.27;                             % hauteur du centre de gravite, distance essieu-roue folle [m]
ecrire('Basculement : %.1f m/s^2 au freinage en descente, %.1f en virage, %.1f en diagonale (cas le plus defavorable)\n', ...
       g*(cos(theta)*x_f/h_G - sin(theta)), g*(b/2)/h_G, g*(b/2)*x_f/hypot(b/2, x_f)/h_G);
% 4d. Frein : energie par arret d'urgence (descente de rampe a 1 m/s, pleine charge)
d_fr = v_couloir^2/(2*a_desc);
E_fr = (0.5*m_eq*v_couloir^2 + m*g*sin(theta)*d_fr - C_rr*m*g*cos(theta)*d_fr)/n_roues_motrices;
QE = 1800; t1 = 0.027; Sh_ue = 80;                  % BFK551-05, 4 N.m : notice Kendrion, tab. 4
ecrire('Frein : %.0f J par frein et par arret d''urgence (QE = %.0f J, marge x%.0f) ; vitesse de roue %.0f tr/min (M_K donne a 100 tr/min)\n', ...
       E_fr, QE, QE/E_fr, w_roue*60/(2*pi));
ecrire('Frein : fermeture t1 = %.0f ms (comprise dans les 80 ms commande + frein de distance_arret.m) ; %.0f arrets/h admissibles a QE\n', ...
       1e3*t1, Sh_ue);

%% Verification : demarrage en rampe simule (couple moteur constant)
dt = 1e-3; t = 0:dt:3; v = zeros(size(t));
F_mot = n_roues_motrices*C_mot(4)*red.i*red.eta/r;
for k = 1:numel(t)-1
    v(k+1) = v(k) + (F_mot - C_rr*m*g*cos(theta) - m*g*sin(theta))/m_eq*dt;
end
a_sim = (v(end) - v(1))/t(end);
ecrire('\n--- Verification : demarrage en rampe simule ---\n');
ecrire('Acceleration obtenue %.4f m/s^2 pour %.2f visee (ecart %.1e)\n', a_sim, a_max, abs(a_sim - a_max));
%% Essai 5 : module de roue (accouplement, clavettes, roulements, limite de courant)
% Catalogue KTR ROTEX GS taille 14, etoile 98 Sh A : T_KN 12,5 N.m, T_Kmax 25 N.m ;
% moyeux 1.0 (aluminium) de 11 mm, alesages 12 et 15 mm. EPOS4 limite a 5 A.
I_lim  = 5.0;                              % limite de courant du variateur [A]
k_choc = 2;                                % facteur de choc (accouplement et clavettes)
T_sort = I_lim*mot.kt*red.i*red.eta;       % couple maximal en sortie [N.m] (sans I0 : majorant pour l'accouplement)
I0     = 0.27;                             % courant a vide [A] (fiche EC 45 flat)
T_util = (I_lim - I0)*mot.kt*red.i*red.eta; % couple utile pour l'acceleration [N.m]
ecrire('--- Module de roue ---\n');
ecrire('Couple de sortie a %.1f A : %.2f N.m (GP 42 C : %.1f N.m) ; avec choc : %.1f N.m (T_Kmax 25)\n', ...
       I_lim, T_sort, red.Mi, k_choc*T_sort);
% Clavettes : p = 2T/(d t2 l), 11 mm portants dans le moyeu
cl = [12 1.8; 15 2.3];                     % [d, t2] en mm (DIN 6885 : 4x4 sur 12, 5x5 sur 15)
for k = 1:2
    p_cl = 2*T_sort/(cl(k,1)*1e-3*cl(k,2)*1e-3*11e-3)/1e6;
    ecrire('Clavette sur %2d mm : %.0f MPa, %.0f MPa avec choc\n', cl(k,1), p_cl, k_choc*p_cl);
end
% Roulements 6004-2RS : 32 mm entre roulements, 30 mm de porte-a-faux
F_ext  = 319*(32 + 30)/32;
ecrire('Roulement exterieur : %.0f N, L10 = %.2e tours (C = 9950 N)\n', F_ext, (9950/F_ext)^3*1e6);
% Sol rugueux (C_rr = 0,06) en rampe avec la limite de 5 A
F_dispo = n_roues_motrices*T_util/r;
F_res   = 0.06*m*g*cos(atan(pente)) + m*g*sin(atan(pente));
ecrire('C_rr 0,06 en rampe : acceleration possible %.2f m/s^2\n', (F_dispo - F_res)/m_eq);
F_75 = n_roues_motrices*(I_lim - I0)*mot.kt*red.i*0.75/r;
F_l  = C_rr*m*g*cos(atan(pente)) + m*g*sin(atan(pente));
ecrire('Rendement 75 %%, sol lisse, en rampe : acceleration possible %.2f m/s^2 ; pointe demandee %.2f A\n', ...
       (F_75 - F_l)/m_eq, 0.186*red.eta/0.75/mot.kt + I0);
ecrire('Test des freins : %.1f N.m a la roue, %.2f A au moteur (rendement 75 %%)\n', 0.9*frein.M, 0.9*frein.M/(red.i*0.75)/mot.kt + I0);

fclose(fid);

%% Figure 40 : decomposition des efforts et points de fonctionnement
fig = figure;
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
noms_f = {'1  couloir 1 m/s', '2  accélération', '3  rampe 1 m/s', '4  démarrage rampe'};
cats = reordercats(categorical(noms_f), noms_f);
bh = barh(ax, cats, F, 'stacked', 'BarWidth', 0.6, 'EdgeColor', 'none');
bh(1).FaceColor = palette(9,:); bh(2).FaceColor = palette(3,:); bh(3).FaceColor = palette(1,:);
set(ax, 'YDir', 'reverse');
xlabel(ax, 'effort de traction total [N]'); xlim(ax, [0 175]);
for k = 1:4
    text(ax, sum(F(k,:)) + 3, cats(k), sprintf('%.0f N', sum(F(k,:))), 'FontSize', 8, 'VerticalAlignment', 'middle');
end
legend(ax, {'roulement', 'pente', 'accélération'}, 'Location', 'southoutside', 'Orientation', 'horizontal', 'Box', 'off');
title(ax, '(a) Effort de traction', 'FontWeight', 'normal', 'FontSize', 8);
ax = nexttile(tl); hold(ax, 'on');
Mv = linspace(0, 0.45, 50);
plot(ax, 1e3*Mv, n_dispo(Mv), 'Color', palette(9,:), 'LineWidth', 1.2, 'DisplayName', 'moteur sous 24 V');
xline(ax, 1e3*mot.Mn, '--', {'couple', 'nominal'}, 'Color', palette(5,:), 'LineWidth', 1.2, 'FontSize', 7, 'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
n_pt = n_mot*[1; 1; 1; v_s/v_couloir];   % cas 4 : fin de l'acceleration constante (profil en S)
plot(ax, 1e3*M_p, n_mot*v_p/v_couloir, 'Color', palette(1,:), 'LineWidth', 1.2, 'DisplayName', 'démarrage en rampe');
plot(ax, 1e3*C_mot, n_pt, 'o', 'MarkerSize', 7, 'MarkerFaceColor', palette(1,:), ...
     'MarkerEdgeColor', 'none', 'DisplayName', 'cas 1 à 4');

for k = 1:4
    text(ax, 1e3*C_mot(k), n_pt(k) - 200, sprintf('%d', k), 'FontSize', 8, 'HorizontalAlignment', 'center');   % figure du rapport : figures_40_50.py, memes valeurs
end
xlabel(ax, 'couple moteur [mN\cdotm]'); ylabel(ax, 'vitesse moteur [tr/min]');
xlim(ax, [0 450]); ylim(ax, [3000 6600]);
lg = legend(ax, 'Location', 'northeast', 'Box', 'off'); lg.ItemTokenSize = [14 8];
title(ax, '(b) Points de fonctionnement', 'FontWeight', 'normal', 'FontSize', 8);
exporter_figure(fig, '40_motorisation', 12.5, 5.6);   % taille d'impression (0,78 x 16 cm)
