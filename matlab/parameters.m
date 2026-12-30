%% parameters.m
% Shared parameters of the hospital logistics robot project
% Biomedical robotics course, Pr. El Hansali, 2026-2027
% Team: Oumayma NASSLAHSEN, Nourelhouda EL ASSALI, Aya ISMAAYL
%
% Every script starts with
%     run('parameters.m')
% Never type these values by hand in another script.
% The team agrees on every change.
%
% SI units everywhere, angles in radians.
% A value set to NaN is still to be chosen, with its source:
% until then, every calculation that uses it gives NaN.

%% 1. Geometry (assignment)
D_roue  = 0.150;          % diameter of the driving wheels [m]
r       = D_roue/2;       % radius of the driving wheels [m] (0.075 m)
b       = 0.50;           % track, distance between the two driving wheels [m]
n_roues_motrices = 2;     % differential drive + 2 caster wheels

%% 2. Masses (assignment)
m_vide   = 80;                 % empty mass [kg]
m_charge = 50;                 % maximum payload (trays, insulated box) [kg]
m        = m_vide + m_charge;  % total mass at full load [kg] (130 kg)
g        = 9.81;               % gravity [m/s^2]

%% 3. Motion (assignment)
v_couloir = 1.0;          % maximum speed in the corridors [m/s]
v_soins   = 0.3;          % maximum speed in care areas [m/s]
a_max     = 0.3;          % maximum acceleration allowed on the load [m/s^2]

%% 4. Ramp (assignment)
pente     = 0.05;         % slope of the access ramp [-] (5 %)
theta     = atan(pente);  % ramp angle [rad] (about 0.0500 rad)

%% 5. Cold chain (assignment)
T_min     = 2;            % minimum temperature of the box [degC]
T_max     = 8;            % maximum temperature of the box [degC]
t_froid   = 45*60;        % holding time [s] (45 min)

%% 6. Odometry error (assignment, task 2)
err_diametre = 0.01;      % relative error on the diameter of one wheel [-] (1 %)

%% 7. Values chosen by the team (assumptions, each with its source)
% Replace NaN with the chosen value and note the source in a comment.
C_rr        = 0.03;       % rolling resistance coefficient [-]               (T4)
                          % polyurethane wheel, 95 Shore A, on a smooth floor (Caster HQ "rolling resistance" sheet: 0.03)
j_max       = 0.5;        % maximum jerk of the S-curve profile [m/s^3]      (T3)
                          % half the comfort threshold of lift passengers (~1 m/s^3;
                          % TK Elevator Momentum sheet: 0.7 to 1.4 m/s^3), because the tubes are more fragile
a_arret     = 0.50;       % emergency stop deceleration [m/s^2]              (T4 -> T5)
                          % two BFK551 brakes alone, torque -10 % (assumption), down the ramp at full load
                          % (0.57 at nominal torque; recomputed in stopping_distance.m)
t_reaction  = 0.15;       % reaction time of the sensors + control [s]       (T5)
                          % 70 ms SICK nanoScan3 (sheet 1100333) + 80 ms control and brake (assumption)
m_conteneur = 5.2;        % mass of the box, included in m_charge [kg]       (T6)
                          % shell 2 kg + PIR foam 1.2 kg + gel 2 kg (thermal_budget.m)
T_ext       = 30;         % ambient temperature in the corridors [degC]      (T6)
                          % corridor without cooling in summer (worst-case assumption)
