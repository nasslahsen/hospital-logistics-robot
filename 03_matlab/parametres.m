%% parametres.m
% Parametres communs du projet "Robot mobile de logistique hospitaliere"
% Robotique biomedicale, Pr. El Hansali, CI3 GBM UM6SS, 2026-2027
% Trinome : NASSLAHSEN Oumayma, EL ASSALI Nourelhouda, ISMAAYL Aya
%
% Utilisation : chaque script commence par
%     run('parametres.m')
% Ne jamais retaper ces valeurs a la main dans un autre script.
% Toute modification est annoncee au groupe.
%
% Unites SI partout, angles en radians.
% Les valeurs marquees NaN sont A FIXER ENSEMBLE, avec leur source :
% tant qu'elles valent NaN, tout calcul qui les utilise donne NaN.

%% 1. Geometrie (enonce)
D_roue  = 0.150;          % diametre des roues motrices [m]
r       = D_roue/2;       % rayon des roues motrices [m] (0.075 m)
b       = 0.50;           % voie, entraxe des deux roues motrices [m]
n_roues_motrices = 2;     % entrainement differentiel + 2 roues folles

%% 2. Masses (enonce)
m_vide   = 80;                 % masse a vide [kg]
m_charge = 50;                 % charge utile max (bacs, conteneur isotherme) [kg]
m        = m_vide + m_charge;  % masse totale en pleine charge [kg] (130 kg)
g        = 9.81;               % acceleration de la pesanteur [m/s^2]

%% 3. Cinematique (enonce)
v_couloir = 1.0;          % vitesse max dans les couloirs [m/s]
v_soins   = 0.3;          % vitesse max en zone de soins [m/s]
a_max     = 0.3;          % acceleration max admissible sur la charge [m/s^2]

%% 4. Rampe (enonce)
pente     = 0.05;         % pente de la rampe d'acces [-] (5 %)
theta     = atan(pente);  % angle de la rampe [rad] (environ 0.0500 rad)

%% 5. Chaine du froid (enonce)
T_min     = 2;            % temperature min du conteneur [degC]
T_max     = 8;            % temperature max du conteneur [degC]
t_froid   = 45*60;        % duree de maintien [s] (45 min)

%% 6. Erreur d'odometrie (enonce, tache 2)
err_diametre = 0.01;      % erreur relative sur le diametre d'une roue [-] (1 %)

%% 7. Valeurs A FIXER ENSEMBLE (hypotheses, source obligatoire)
% Remplacer NaN par la valeur retenue et noter la source en commentaire.
C_rr        = 0.03;       % coefficient de resistance au roulement [-]       (T4)
                          % roue polyurethane 95 Shore A sur sol lisse (fiche Caster HQ "rolling resistance" : 0,03)
j_max       = 0.5;        % jerk max du profil en S [m/s^3]                  (T3)
                          % moitie du seuil de confort des passagers d'ascenseur (~1 m/s^3 ;
                          % fiche TK Elevator Momentum : 0,7 a 1,4 m/s^3), les tubes etant plus fragiles
a_arret     = 0.50;       % deceleration d'arret d'urgence [m/s^2]           (T4 -> T5)
                          % deux freins BFK551 seuls, couple -10 % (hypothese), descente de rampe a pleine charge
                          % (0,57 au couple nominal ; recalcule dans distance_arret.m)
t_reaction  = 0.15;       % temps de reaction capteurs + commande [s]        (T5)
                          % 70 ms SICK nanoScan3 (fiche 1100333) + 80 ms commande et frein (hypothese)
m_conteneur = 5.2;        % masse du conteneur, comprise dans m_charge [kg]  (T6)
                          % coque 2 kg + mousse PIR 1,2 kg + gel 2 kg (bilan_thermique.m)
T_ext       = 30;         % temperature ambiante dans les couloirs [degC]    (T6)
                          % couloir non climatise en ete (hypothese defavorable)
