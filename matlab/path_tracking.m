%% path_tracking.m
% Task 2 (part 2): path planning and path following
% - real floor plan (HGR Al Idrissi, Kenitra; JICA 2006) turned into an occupancy grid
% - A* planning (compared with Dijkstra, and with plannerAStarGrid if available)
% - pure pursuit following, speed limited by zone, by a_max and in turns
% - test 1: nominal; test 2: effect of the lookahead distance L;
%   test 3: odometry drift with a 1 % error on the diameter of one wheel
% Biomedical robotics course, Pr. El Hansali, 2026-2027 - O. Nasslahsen
%
% Run from the matlab folder. SI units, angles in radians.

clear; close all; clc;
run('parameters.m')
addpath('style');   % um6ss_style, um6ss_commas
% Palette: arc = order of the spectrum (blue,
% teal, green, yellow, orange, coral, violet); palette = order of the roles
% (blue, green, orange, violet, coral, teal, mauve, taupe, grey, yellow).
arc = [0.227 0.435 0.753; 0.176 0.690 0.710; 0.302 0.682 0.431; 0.949 0.710 0.188;
       0.949 0.529 0.231; 0.902 0.361 0.353; 0.525 0.408 0.761];
palette = [arc([1 3 5 7 6 2],:); 0.690 0.482 0.596; 0.561 0.482 0.416; 0.506 0.522 0.533; arc(4,:)];
arc_n = @(n) arc(round(linspace(1, size(arc,1), n)),:);   % n colours spread over the spectrum
police = 'Times New Roman';                        % the installed serif font closest to Latin Modern
for cand = {'Latin Modern Roman', 'LM Roman 10', 'CMU Serif', 'Cambria'}
    if any(strcmpi(listfonts, cand{1})), police = cand{1}; break; end
end
set(groot, 'defaultAxesColorOrder', palette, 'defaultAxesFontName', police, 'defaultTextFontName', police);

dossier_fig   = fullfile('..', 'figures');
dossier_notes = 'results';
if ~exist(dossier_fig, 'dir');   mkdir(dossier_fig);   end
if ~exist(dossier_notes, 'dir'); mkdir(dossier_notes); end
fid = fopen(fullfile(dossier_notes, 'path_tracking.txt'), 'w');
ecrire = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];

%% Assumptions of task 2 (not given by the assignment)
res      = 0.10;   % resolution of the occupancy grid [m]
r_robot  = 0.35;   % half width of the robot (track 0.50 m + wheels and cover) [m]
marge    = 0.10;   % safety margin added to the inflated obstacles [m]
L_nom    = 0.45;   % nominal lookahead distance of the pure pursuit [m] (chosen with test 2)
dt       = 0.02;   % simulation step (control period, 50 Hz) [s]
delai_E3 = 10*60;  % requirement E3 (task 1): delivery in less than 10 min [s]
% How a_max is shared (requirement E1 on the norm of the load acceleration):
a_lat_max = 0.8*a_max;   % sideways acceleration allowed in turns [m/s^2]
a_frein   = 0.6*a_max;   % deceleration planned before a turn and at the end [m/s^2]
                         % 0.8^2 + 0.6^2 = 1: the norm stays <= a_max
tau_v = 0.3;             % time constant of the speed loop [s]
if isnan(j_max)          % jerk: value of T3 once it is chosen
    j_lim = 0.5;         % temporary assumption [m/s^3]
else
    j_lim = j_max;
end

%% 1. Real floor plan: mother and child wing of the HGR Al Idrissi (Kenitra)
% Source: JICA, basic design study report (2006), plan no. 2
% "Plan d'Etage, El Idrisi HGR, Kenitra". The occupancy grid (0.1 m) is
% extracted from the plan by map/extract_map.py: walls and partitions kept,
% furniture and dimensions removed, outside of the building occupied.
% Trip: samples from the delivery room to the laboratory of the
% existing building, through the delivery corridor, the theatre corridor and the passage.
G = imread(fullfile('map', 'kenitra_grid.png'));
occ = flipud(G < 128);                             % row 1 = smallest y
[Ny, Nx] = size(occ); Lx = Nx*res; Ly = Ny*res;
xc = ((1:Nx) - 0.5)*res; yc = ((1:Ny) - 0.5)*res;
[XC, YC] = meshgrid(xc, yc);                       % row = y, column = x
dans = @(x1,x2,y1,y2) (XC >= x1 & XC <= x2 & YC >= y1 & YC <= y2);

% Temporary obstacles added to the plan (assumptions)
occ = occ | dans(30.0, 32.0, 15.2, 15.9);          % stretcher parked along the corridor
occ = occ | dans(38.9, 39.5, 10.5, 11.5);          % care trolley in the theatre corridor

% Traffic corridors (v_couloir); the rest of the wing is a care area (v_soins)
couloir    = @(x,y) (x >= 20.9 & x <= 38.7 & y >= 15.0 & y <= 17.8) | ...
                    (x >= 38.5 & x <= 41.4 & y <= 17.8);
zone_soins = @(x,y) ~couloir(x,y);

% Obstacles inflated by the half width of the robot and the margin
D_obs    = bwdist(occ)*res;               % distance to the centre of the nearest obstacle [m]
occ_gonf = D_obs <= (r_robot + marge);

lieux = struct('nom', {['Waiting' newline 'hall'], ['Consult.' newline '2'], 'Scans', ['Care' newline 'room'], 'Store', ...
                       'Delivery', ['Nurses''' newline 'station'], ['Newborn' newline 'care'], ['Wash' newline 'room'], ...
                       'Expectant', ['Rest' newline 'room'], 'Office', ['Consult.' newline '1'], ['Family' newline 'planning'], 'Major', ...
                       ['Recovery' newline 'room'], ['Operating' newline 'room 1'], ['Operating' newline 'room 2'], ['Theatre' newline 'hall'], ['Airlock,' newline 'sterilis.'], ...
                       'Passage', ['To the' newline 'laboratory']}, ...
               'xy',  {[11.4 18.6], [8.0 24.0], [11.5 24.7], [14.6 24.0], [18.6 24.2], ...
                       [33.5 24.2], [29.8 19.8], [25.4 19.1], [36.4 19.6], ...
                       [33.0 11.3], [25.6 9.8], [7.9 10.3], [10.6 10.3], [13.6 10.3], [17.8 10.3], ...
                       [44.0 21.3], [48.7 22.5], [48.7 11.7], [44.0 15.6], [49.9 15.6], ...
                       [43.0 4.6], [45.6 3.0]});

depart  = [27.55, 24.85];  % delivery room (centre of a cell)
arrivee = [40.05, 2.15];   % end of the passage, entrance of the existing building (centre of a cell)
vers_idx = @(p) [floor(p(2)/res) + 1, floor(p(1)/res) + 1];   % [iy ix]

%% 2. Planning: A*, Dijkstra and check with plannerAStarGrid
tic; [ch_a, nexp_a] = astar_grille(occ_gonf, vers_idx(depart), vers_idx(arrivee), res, true);  t_a = toc;
% A* with a clearance cost: linear penalty closer than d_conf to an obstacle
d_conf = 1.0; lambda = 2;
pen = 1 + lambda*max(0, d_conf - D_obs)/d_conf;
[ch_c, nexp_c] = astar_grille(occ_gonf, vers_idx(depart), vers_idx(arrivee), res, true, pen);
P_c = [xc(ch_c(:,2))', yc(ch_c(:,1))'];
long_c = sum(hypot(diff(P_c(:,1)), diff(P_c(:,2))));
tic; [ch_d, nexp_d] = astar_grille(occ_gonf, vers_idx(depart), vers_idx(arrivee), res, false); t_d = toc;
P_a = [xc(ch_a(:,2))', yc(ch_a(:,1))'];
P_d = [xc(ch_d(:,2))', yc(ch_d(:,1))'];
long_a = sum(hypot(diff(P_a(:,1)), diff(P_a(:,2))));
long_d = sum(hypot(diff(P_d(:,1)), diff(P_d(:,2))));
ecrire('--- Planning (grid %d x %d, resolution %.2f m) ---\n', Nx, Ny, res);
ecrire('A*       : length %.2f m, %d expanded nodes, %.2f s\n', long_a, nexp_a, t_a);
ecrire('Dijkstra : length %.2f m, %d expanded nodes, %.2f s\n', long_d, nexp_d, t_d);
ecrire('Length difference A* / Dijkstra: %.2e m; ratio of expanded nodes: %.2f\n', ...
       abs(long_a - long_d), nexp_d/nexp_a);
deg = @(Q) D_obs(sub2ind(size(D_obs), floor(Q(:,2)/res) + 1, floor(Q(:,1)/res) + 1)) - res/2 - r_robot;
ecrire('A* with a clearance cost (d_conf = %.1f m, lambda = %g): length %.2f m (+%.1f %%), %d nodes\n', ...
       d_conf, lambda, long_c, 100*(long_c/long_a - 1), nexp_c);
ecrire('Smallest gap between robot and obstacle along the path: A* distance %.3f m, A* clearance %.3f m\n', ...
       min(deg(P_a)), min(deg(P_c)));
long_ref = NaN;
try
    carte = binaryOccupancyMap(flipud(occ_gonf), 1/res);
    planif = plannerAStarGrid(carte);
    sg = @(p) [Ny - floor(p(2)/res), floor(p(1)/res) + 1];   % [row column] of the toolbox
    ch_ref = plan(planif, sg(depart), sg(arrivee));
    P_ref = [xc(ch_ref(:,2))', yc(Ny - ch_ref(:,1) + 1)'];
    long_ref = sum(hypot(diff(P_ref(:,1)), diff(P_ref(:,2))));
    ecrire('plannerAStarGrid (Navigation Toolbox): length %.2f m, relative difference %.2f %%\n', ...
           long_ref, 100*(long_a - long_ref)/long_ref);
catch err
    ecrire('plannerAStarGrid indisponible (%s) : verification sautee\n', err.message);
end

% Smoothing of the A* path: moving average over 1 m to remove the 45 deg steps
% of the 8-connected grid; the smoothed path must stay in the inflated free space.
% The largest window (1.0 m at most) that keeps the path free is used.
for fenetre = [1.0 0.8 0.6 0.4 0.2 0]
    n_lis = round(fenetre/res) + 1; h = floor(n_lis/2);
    Ppad = [repmat(P_c(1,:), h, 1); P_c; repmat(P_c(end,:), h, 1)];   % fixed ends
    P = movmean(Ppad, n_lis, 1, 'Endpoints', 'discard');
    P(1,:) = P_c(1,:); P(end,:) = P_c(end,:);
    libre = ~occ_gonf(sub2ind(size(occ_gonf), floor(P(:,2)/res) + 1, floor(P(:,1)/res) + 1));
    if all(libre), break; end
end
% Resampling with a constant step (res): removes the nearly identical points
% left by the smoothing at the ends (needed to estimate the curvature).
s_l = [0; cumsum(hypot(diff(P(:,1)), diff(P(:,2))))];
[s_u, iu] = unique(s_l);
s_new = unique([0:res:s_u(end), s_u(end)])';
P = interp1(s_u, P(iu,:), s_new);
long_l = sum(hypot(diff(P(:,1)), diff(P(:,2))));
ecart_lis = max(dist_polyligne(P_c, P));
ecrire('Smoothed path (window %.1f m): length %.2f m, max distance to the A* path %.3f m, in free space: %s, smallest gap %.3f m\n', ...
       (n_lis - 1)*res, long_l, ecart_lis, ternaire(all(libre), 'yes', 'no'), min(deg(P)));

%% 3. Options shared by the simulations
opt = struct('L', L_nom, 'dt', dt, 'r', r, 'b', b, 'r_d', r, 'r_g', r, ...
             'a_max', a_max, 'a_lat_max', a_lat_max, 'a_frein', a_frein, ...
             'v_couloir', v_couloir, 'v_soins', v_soins, ...
             'tau_v', tau_v, 'j_lim', j_lim, 'Tmax', 600, 'zone_soins', zone_soins, ...
             'v_min_lat', 0.05);
th0 = atan2(P(6,2) - P(1,2), P(6,1) - P(1,1));    % initial heading along the start of the path
X0  = [depart(:); th0];

%% 4. Test 1: nominal case
S1 = simuler_pp(P, X0, opt);
e1 = dist_polyligne(P, S1.Xr(1:2,:)');
col1 = collision(S1.Xr, D_obs, res, r_robot, xc, yc);
ecrire('\n--- Test 1: nominal (L = %.2f m) ---\n', L_nom);
ecrire('Trip time: %.1f s (requirement E3: %.0f s) -> %s\n', S1.t(end), delai_E3, ...
       ternaire(S1.t(end) <= delai_E3, 'met', 'NOT met'));
ecrire('Distance driven: %.2f m; final distance to the goal: %.3f m\n', S1.s(end), ...
       hypot(S1.Xr(1,end) - arrivee(1), S1.Xr(2,end) - arrivee(2)));
ecrire('Distance to the path: RMS %.3f m, max %.3f m\n', rms(e1), max(e1));
ecrire('Max forward acceleration: %.3f m/s^2; max sideways: %.3f m/s^2; max norm: %.3f m/s^2 (a_max = %.2f)\n', ...
       max(abs(S1.alon)), max(abs(S1.alat)), max(hypot(S1.alon, S1.alat)), a_max);
ecrire('Max jerk: forward %.3f m/s^3; sideways %.3f m/s^3 (j_lim = %.2f); time above a_max: %.2f s\n', ...
       max(abs(diff(S1.alon)))/dt, max(abs(diff(S1.alat)))/dt, j_lim, ...
       dt*sum(hypot(S1.alon, S1.alat) > a_max + 1e-6));
ecrire('Max wheel speed: %.2f rad/s (%.1f rpm)\n', max(abs([S1.wd S1.wg])), ...
       max(abs([S1.wd S1.wg]))*60/(2*pi));
ecrire('Collision with a real obstacle: %s\n', ternaire(col1.oui, 'yes', 'no'));
ecrire('Smallest gap between the robot and an obstacle: %.3f m, at (%.1f ; %.1f) m\n', ...
       col1.marge_min, S1.Xr(1,col1.kmin), S1.Xr(2,col1.kmin));
[~, k_emax] = max(e1);
ecrire('Max distance to the path reached at (%.1f ; %.1f) m\n', S1.Xr(1,k_emax), S1.Xr(2,k_emax));

%% 5. Test 2: effect of the lookahead distance L
L_tests = [0.3 0.45 0.6 1.0 1.5];
tab2 = zeros(numel(L_tests), 7);
S2 = cell(size(L_tests));
ecrire('\n--- Test 2: effect of L ---\n');
ecrire('%6s %9s %9s %9s %10s %9s %11s\n', 'L [m]', 'RMS [m]', 'max [m]', 'time [s]', 'alat [m/s2]', 'gap [m]  ', 'TV w [rad]');
for k = 1:numel(L_tests)
    o = opt; o.L = L_tests(k);
    S2{k} = simuler_pp(P, X0, o);
    ek = dist_polyligne(P, S2{k}.Xr(1:2,:)');
    ck = collision(S2{k}.Xr, D_obs, res, r_robot, xc, yc);
    w_rob = r*(S2{k}.wd - S2{k}.wg)/b;                % commanded turning speed [rad/s]
    tv_w  = sum(abs(diff(w_rob)));                    % total variation: smoothness of the command
    tab2(k,:) = [L_tests(k), rms(ek), max(ek), S2{k}.t(end), max(abs(S2{k}.alat)), ck.marge_min, tv_w];
    ecrire('%6.2f %9.3f %9.3f %9.1f %10.3f %9.3f %11.1f\n', tab2(k,:));
end

%% 6. Test 3: odometry drift (diameter error on the right wheel)
% 6a. Analytical check in a straight line (open loop, 20 m at 1 m/s)
e  = err_diametre;
rd = r*(1 + e); rg = r;
w_cmd = v_couloir/r;  T_ld = 20;  t_ld = 0:dt:T_ld;
X_ld = zeros(3, numel(t_ld));
for k = 1:numel(t_ld)-1
    X_ld(:,k+1) = pas_unicycle(X_ld(:,k), (rd + rg)/2*w_cmd, (rd - rg)/b*w_cmd, dt);
end
R_reel = b*(rd + rg)/(2*(rd - rg));                % real radius of the unwanted turn [m]
w_reel = (rd - rg)/b*w_cmd;
x_th = R_reel*sin(w_reel*t_ld);  y_th = R_reel*(1 - cos(w_reel*t_ld));
s_od = v_couloir*t_ld;                              % distance estimated by the odometry
y_approx = e*s_od.^2/(2*b);                         % small angle approximation
err_sim_th = max(hypot(X_ld(1,:) - x_th, X_ld(2,:) - y_th));
ecrire('\n--- Test 3a: straight line of 20 m, right wheel +%.0f %% ---\n', 100*e);
ecrire('Radius of the unwanted turn: %.2f m; final heading: %.4f rad (%.1f deg)\n', R_reel, X_ld(3,end), rad2deg(X_ld(3,end)));
ecrire('Final sideways error: simulated %.3f m, exact analytical %.3f m, approximate e*s^2/(2b) %.3f m\n', ...
       X_ld(2,end), y_th(end), y_approx(end));
ecrire('Largest difference simulated / analytical: %.2e m; error of the approximation: %.1f %%\n', ...
       err_sim_th, 100*abs(y_approx(end) - y_th(end))/y_th(end));

% 6b. Whole trip in closed loop on the odometry alone
e_tests = [0.001 0.005 0.01 -0.01];
ecrire('\n--- Test 3b: whole trip, control on the odometry alone ---\n');
ecrire('%9s %12s %12s %14s %12s\n', 'e [%]', 'end error [m]', 'max error [m]', 'collision', 's coll. [m]');
tab3 = zeros(numel(e_tests), 4); S3 = cell(size(e_tests));
for k = 1:numel(e_tests)
    o = opt; o.r_d = r*(1 + e_tests(k));
    S3{k} = simuler_pp(P, X0, o);
    ecart = hypot(S3{k}.Xr(1,:) - S3{k}.Xe(1,:), S3{k}.Xr(2,:) - S3{k}.Xe(2,:));
    ck = collision(S3{k}.Xr, D_obs, res, r_robot, xc, yc);
    s_coll = NaN; if ck.oui, s_coll = S3{k}.s(ck.k1); end
    tab3(k,:) = [100*e_tests(k), ecart(end), max(ecart), s_coll];
    ecrire('%9.1f %12.3f %12.3f %14s %12.2f\n', 100*e_tests(k), ecart(end), max(ecart), ...
           ternaire(ck.oui, 'yes', 'no'), s_coll);
end

% 6c. Scale error: both wheels +1 % (wear, tyre pressure)
o = opt; o.r_d = r*1.01; o.r_g = r*1.01;
S3c = simuler_pp(P, X0, o);
ecart = hypot(S3c.Xr(1,:) - S3c.Xe(1,:), S3c.Xr(2,:) - S3c.Xe(2,:));
ck = collision(S3c.Xr, D_obs, res, r_robot, xc, yc);
ecrire('\n--- Test 3c: both wheels +1 %% (scale error) ---\n');
ecrire('End error %.3f m, max %.3f m over %.2f m; collision: %s; smallest gap %.3f m\n', ...
       ecart(end), max(ecart), S3c.s(end), ternaire(ck.oui, 'yes', 'no'), ck.marge_min);
fclose(fid);

%% 7. Figures (report style: palette, serif font, vector PDF)
% Map: walls in dark grey, inflated zone in light grey, care
% areas tinted blue, corridors in white, outside of the building in very light grey.
D_libre = bwdist(~occ)*res;
exterieur = occ & D_libre > 0.35;
c_mur = [0.25 0.25 0.25]; c_gonf = [0.85 0.85 0.86]; c_soins = [0.90 0.93 0.97]; c_ext = [0.96 0.96 0.96];
img = ones(Ny, Nx, 3);
for c = 1:3
    canal = ones(Ny, Nx);
    canal(zone_soins(XC, YC)) = c_soins(c);
    canal(occ_gonf) = c_gonf(c);
    canal(occ) = c_mur(c);
    canal(exterieur) = c_ext(c);
    img(:,:,c) = canal;
end
lieux(end).xy = [44.6 2.2];
tracer_carte = @(ax) tracer_fond(ax, img, xc, yc, lieux);
% plans printed at 11-13 cm: only the rooms of the flows and landmarks, otherwise the names overlap
lieux_plan = lieux(contains({lieux.nom}, {'Waiting', 'Store', 'Delivery', 'Expectant', 'Recovery', 'room 1', 'room 2', 'laboratory'}));
tracer_plan = @(ax) tracer_fond(ax, img, xc, yc, lieux_plan);
coul = palette;
mk_dep = {'o', 'MarkerSize', 6, 'MarkerFaceColor', coul(2,:), 'MarkerEdgeColor', 'k', 'DisplayName', 'Start'};
mk_arr = {'s', 'MarkerSize', 6, 'MarkerFaceColor', coul(5,:), 'MarkerEdgeColor', 'k', 'DisplayName', 'End'};

% Figure: original JICA plan and extracted occupancy grid
fig = figure('Color','w');
tl = tiledlayout(fig, 2, 1, 'TileSpacing','compact', 'Padding','compact');
ax = nexttile(tl); hold(ax, 'on');
plan = imread(fullfile('map', 'kenitra_plan.png'));
image(ax, 'XData', [0 Lx], 'YData', [Ly 0], 'CData', repmat(plan, 1, 1, 3));
axis(ax, 'equal'); axis(ax, [0 Lx 0 Ly]); um6ss_style(ax); grid(ax, 'off');
ylabel(ax, 'y [m]'); title(ax, '(a) Original floor plan (JICA, 2006)', 'FontWeight','normal', 'FontSize', 9);
ax = nexttile(tl); tracer_carte(ax);
title(ax, '(b) Extracted occupancy grid (0,1 m) and speed zones', 'FontWeight','normal', 'FontSize', 9);
exporter(fig, '23_floor-plan-and-grid', 16, 16.5);

% Figure: logistics flows on the plan (chapter 1)
fig = figure('Color','w');
ax = axes(fig); tracer_plan(ax);
fleche(ax, [29.6 22.5; 29.6 16.6; 39.6 16.6; 39.6 2.8], coul(1,:), 'Samples to the laboratory');
fleche(ax, [40.5 2.8; 40.5 16.1; 24.0 16.1; 19.5 17.5; 19.5 21.8], coul(3,:), 'Medicines and bags from the pharmacy');
fleche(ax, [49.9 14.6; 48.7 13.2], coul(2,:), 'Sterile instruments to the operating rooms');
fleche(ax, [49.9 17.2; 48.7 20.2], coul(2,:), '');
legend(ax, 'Location', 'southoutside', 'NumColumns', 1, 'Box', 'off');
exporter(fig, '12_logistics-flows', 10.9, 8.2);   % printed size (0.68 x 16 cm)

% Figure: map and planned paths
fig = figure('Color','w');
ax = axes(fig); tracer_plan(ax);
plot(ax, P_d(:,1), P_d(:,2), '-', 'Color', coul(3,:), 'LineWidth', 3, 'DisplayName', sprintf('Dijkstra (%.1f m)', long_d));
plot(ax, P_a(:,1), P_a(:,2), '-', 'Color', coul(1,:), 'LineWidth', 1.2, 'DisplayName', sprintf('A* distance (%.1f m)', long_a));
plot(ax, P_c(:,1), P_c(:,2), '-', 'Color', coul(2,:), 'LineWidth', 1.4, 'DisplayName', sprintf('A* clearance (%.1f m)', long_c));
plot(ax, P(:,1), P(:,2), 'k:', 'LineWidth', 1.0, 'DisplayName', sprintf('smoothed (%.1f m)', long_l));
plot(ax, depart(1), depart(2), mk_dep{:});
plot(ax, arrivee(1), arrivee(2), mk_arr{:});
legend(ax, 'Location', 'southoutside', 'NumColumns', 3, 'Box', 'off');
exporter(fig, '24_astar-path', 12.8, 8.4);   % printed size (0.80 x 16 cm)

% Figure: nominal test over time
fig = figure('Color','w');
tl = tiledlayout(fig, 2, 2, 'TileSpacing','compact', 'Padding','compact');
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, S1.t, S1.v, 'Color', coul(1,:), 'LineWidth', 1.4);
yline(ax, v_soins, ':', 'v_{care}', 'FontSize', 8); yline(ax, v_couloir, ':', 'v_{corridor}', 'FontSize', 8);
xlabel(ax, 't [s]'); ylabel(ax, 'v [m/s]'); title(ax, '(a) Robot speed', 'FontWeight','normal', 'FontSize', 9); ylim(ax, [0 1.15]);
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, S1.t, S1.wd, 'Color', coul(1,:), 'LineWidth', 1.4, 'DisplayName', '\omega_d');
plot(ax, S1.t, S1.wg, 'Color', coul(2,:), 'LineWidth', 1.4, 'DisplayName', '\omega_g');
xlabel(ax, 't [s]'); ylabel(ax, '\omega [rad/s]'); title(ax, '(b) Wheel speeds', 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location','northwest', 'Box', 'off');
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, S1.t, S1.alon, 'Color', coul(1,:), 'LineWidth', 1.0, 'DisplayName', 'longitudinale');
plot(ax, S1.t, S1.alat, 'Color', coul(3,:), 'LineWidth', 1.0, 'DisplayName', 'sideways');
yline(ax, [-a_max a_max], '--', 'Color', [0.4 0.4 0.4], 'HandleVisibility','off');
xlabel(ax, 't [s]'); ylabel(ax, 'a [m/s^2]'); title(ax, '(c) Accelerations of the load', 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location','north', 'Orientation','horizontal', 'Box', 'off'); ylim(ax, [-0.4 0.55]);
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, S1.t, 100*e1, 'Color', coul(1,:), 'LineWidth', 1.4);
xlabel(ax, 't [s]'); ylabel(ax, 'error [cm]'); title(ax, '(d) Distance to the path', 'FontWeight','normal', 'FontSize', 9);
exporter(fig, '26_tracking-nominal', 12.5, 7.8);   % printed size (0.78 x 16 cm)

% Figure: effect of L (zoom around the point of largest error in test 1)
xz = S1.Xr(1,k_emax); yz = S1.Xr(2,k_emax);
fig = figure('Color','w');
tl = tiledlayout(fig, 1, 2, 'TileSpacing','compact', 'Padding','compact');
ax = nexttile(tl); tracer_carte(ax); delete(findobj(ax, 'Type', 'text'));
plot(ax, P(:,1), P(:,2), 'k--', 'LineWidth', 1.0, 'DisplayName', 'Smoothed path');
cL = arc_n(numel(L_tests));
for k = 1:numel(L_tests)
    plot(ax, S2{k}.Xr(1,:), S2{k}.Xr(2,:), '-', 'Color', cL(k,:), 'LineWidth', 1.2, ...
         'DisplayName', strrep(sprintf('L = %g m', L_tests(k)), '.', ','));
end
xlim(ax, xz + [-3.5 3.5]); ylim(ax, yz + [-3.5 3.5]);
title(ax, '(a) Zoom on the tightest turn', 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location', 'eastoutside', 'Box', 'off');
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, tab2(:,1), 100*tab2(:,2), 'o-', 'Color', coul(1,:), 'LineWidth', 1.4, 'DisplayName', 'RMS error');
plot(ax, tab2(:,1), 100*tab2(:,3), 's-', 'Color', coul(2,:), 'LineWidth', 1.4, 'DisplayName', 'max error');
plot(ax, tab2(:,1), 100*tab2(:,6), 'd-', 'Color', coul(3,:), 'LineWidth', 1.4, 'DisplayName', 'smallest gap');
xlabel(ax, 'L [m]'); ylabel(ax, 'error, gap [cm]'); title(ax, '(b) Error indicators', 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location','southoutside', 'NumColumns', 2, 'Box', 'off');
exporter(fig, '27_lookahead-influence', 13.1, 6.55);   % printed size (0.82 x 16 cm)

% Figure: odometry drift
k1 = find(e_tests == err_diametre, 1);
c3 = collision(S3{k1}.Xr, D_obs, res, r_robot, xc, yc);
fig = figure('Color','w');
tl = tiledlayout(fig, 1, 2, 'TileSpacing','compact', 'Padding','compact');
ax = nexttile(tl);
garde = contains({lieux.nom}, {'Delivery', 'laboratory'});   % narrow panel: start and end only
tracer_fond(ax, img, xc, yc, lieux(garde));
plot(ax, P(:,1), P(:,2), 'k--', 'LineWidth', 1.0, 'DisplayName', 'Smoothed path');
plot(ax, S3{k1}.Xe(1,:), S3{k1}.Xe(2,:), '-', 'Color', coul(1,:), 'LineWidth', 1.3, 'DisplayName', 'Estimated (odometry)');
plot(ax, S3{k1}.Xr(1,:), S3{k1}.Xr(2,:), '-', 'Color', coul(5,:), 'LineWidth', 1.3, 'DisplayName', 'Real');
if c3.oui
    plot(ax, S3{k1}.Xr(1,c3.k1), S3{k1}.Xr(2,c3.k1), 'kx', 'MarkerSize', 9, 'LineWidth', 1.8, 'DisplayName', 'First contact');
end
title(ax, sprintf('(a) Right wheel %+.0f %%, odometry alone', 100*err_diametre), 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location', 'southoutside', 'NumColumns', 2, 'Box', 'off');
ax = nexttile(tl); um6ss_style(ax); hold(ax, 'on');
plot(ax, s_od, X_ld(2,:), 'Color', coul(1,:), 'LineWidth', 3, 'DisplayName', 'simulated');
plot(ax, s_od, y_th, '--', 'Color', coul(3,:), 'LineWidth', 1.4, 'DisplayName', 'exact analytical');
plot(ax, s_od, y_approx, ':', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.4, 'DisplayName', 'approximate e s^2/(2b)');
xlabel(ax, 'estimated distance s [m]'); ylabel(ax, 'sideways error [m]');
title(ax, '(b) Straight line commanded at 1 m/s', 'FontWeight','normal', 'FontSize', 9);
legend(ax, 'Location','northwest', 'Box', 'off');
exporter(fig, '28_odometry-drift', 13.1, 6.4);   % printed size (0.82 x 16 cm)

save(fullfile(dossier_notes, 'path_tracking.mat'), 'P', 'P_a', 'P_c', 'P_d', 'long_l', 'long_c', 'S1', 'tab2', 'tab3', 'long_a', 'long_d', 'long_ref', ...
     'nexp_a', 'nexp_d', 'X_ld', 'y_th', 'y_approx');
fprintf('\nFigures and results written.\n');

%% Local functions
function [chemin, n_exp] = astar_grille(occ, s, g, res, avec_heuristique, pen)
% A* on an 8-connected grid. s, g: [iy ix]. Euclidean cost.
% Heuristic: Euclidean distance (admissible and consistent).
% Without the heuristic, the algorithm is Dijkstra.
% pen (optional): factor >= 1 applied to the cost of entering each cell
% (clearance cost); the heuristic stays admissible because cost >= distance.
    if nargin < 6, pen = ones(size(occ)); end
    [Ny, Nx] = size(occ); N = Ny*Nx;
    gc = inf(N,1); f = inf(N,1); parent = zeros(N,1); ferme = false(N,1);
    si = sub2ind([Ny Nx], s(1), s(2)); gi = sub2ind([Ny Nx], g(1), g(2));
    if avec_heuristique, h = @(iy,ix) res*hypot(iy - g(1), ix - g(2)); else, h = @(iy,ix) 0; end
    gc(si) = 0; f(si) = h(s(1), s(2));
    ouverts = si; n_exp = 0;
    d = [-1 -1; -1 0; -1 1; 0 -1; 0 1; 1 -1; 1 0; 1 1];
    cout = res*hypot(d(:,1), d(:,2));
    while ~isempty(ouverts)
        [~, k] = min(f(ouverts)); cur = ouverts(k);
        ouverts(k) = ouverts(end); ouverts(end) = [];
        if ferme(cur), continue; end
        ferme(cur) = true; n_exp = n_exp + 1;
        if cur == gi, break; end
        cy = mod(cur - 1, Ny) + 1; cx = floor((cur - 1)/Ny) + 1;
        for m = 1:8
            ny = cy + d(m,1); nx = cx + d(m,2);
            if ny < 1 || ny > Ny || nx < 1 || nx > Nx || occ(ny,nx), continue; end
            if d(m,1) ~= 0 && d(m,2) ~= 0 && (occ(ny,cx) || occ(cy,nx)), continue; end  % no cutting of corners
            ni = ny + (nx - 1)*Ny;
            if ferme(ni), continue; end
            gn = gc(cur) + cout(m)*pen(ny,nx);
            if gn < gc(ni)
                gc(ni) = gn; f(ni) = gn + h(ny,nx); parent(ni) = cur;
                ouverts(end+1) = ni; %#ok<AGROW>
            end
        end
    end
    if ~ferme(gi), error('No path found'); end
    idx = gi; while idx(end) ~= si, idx(end+1) = parent(idx(end)); end %#ok<AGROW>
    idx = flipud(idx(:));
    chemin = [mod(idx - 1, Ny) + 1, floor((idx - 1)/Ny) + 1];
end

function S = simuler_pp(P, X0, o)
% Follows path P with pure pursuit. The control uses the pose estimated by the
% odometry (nominal radii); the real robot moves with the radii o.r_d, o.r_g.
    nP = size(P,1);
    s_chemin = [0; cumsum(hypot(diff(P(:,1)), diff(P(:,2))))];
    % Speed profile prepared along the path:
    % curvature estimated over a window of +/- L (what the pure pursuit will follow),
    % speed limited by the zone and by a_lat = v^2 kappa <= a_lat_max,
    % then a backward pass to brake before the turns and the end (a_lon <= a_max).
    n = max(1, round(o.L/mean(diff(s_chemin))));
    i0 = max((1:nP)' - n, 1); i1 = min((1:nP)' + n, nP);
    psi_av = atan2(P(:,2) - P(i0,2), P(:,1) - P(i0,1));
    psi_ap = atan2(P(i1,2) - P(:,2), P(i1,1) - P(:,1));
    psi_av(i0 == (1:nP)') = psi_ap(i0 == (1:nP)');   % start: one-sided estimate
    psi_ap(i1 == (1:nP)') = psi_av(i1 == (1:nP)');   % end: same
    dpsi = abs(atan2(sin(psi_ap - psi_av), cos(psi_ap - psi_av)));
    kappa_ch = dpsi/o.L;                       % cautious estimate (turn driven over L)
    v_prof = min(o.v_couloir, sqrt(o.a_lat_max./max(kappa_ch, 1e-6)));
    v_prof(o.zone_soins(P(:,1), P(:,2))) = min(v_prof(o.zone_soins(P(:,1), P(:,2))), o.v_soins);
    v_prof(end) = 0;
    for i = nP-1:-1:1
        v_prof(i) = min(v_prof(i), sqrt(v_prof(i+1)^2 + 2*0.8*o.a_frein*(s_chemin(i+1) - s_chemin(i))));
    end
    Nmax = round(o.Tmax/o.dt);
    [t, v_h, wd, wg, alon, alat, s] = deal(zeros(1, Nmax));
    Xr_h = zeros(3, Nmax); Xe_h = zeros(3, Nmax);
    Xr = X0; Xe = X0; v = 0; a_lon = 0; a_lat = 0; idx = 1; vr_prec = 0; s_cum = 0; s_chemin = s_chemin(:)'; v_prof = v_prof(:)';
    J_inv = [1/o.r, o.b/(2*o.r); 1/o.r, -o.b/(2*o.r)];
    for k = 1:Nmax
        % nearest point of the path (window sliding forward)
        fen = idx:min(idx + 50, nP);
        [~, j] = min(hypot(P(fen,1) - Xe(1), P(fen,2) - Xe(2))); idx = fen(j);
        % continuous distance along the path (projection on the current segment)
        i1 = min(idx, nP - 1); tg = P(i1+1,:) - P(i1,:); tg = tg/max(norm(tg), 1e-9);
        s_proj = min(max(s_chemin(i1) + (Xe(1:2)' - P(i1,:))*tg', 0), s_chemin(end));
        s_rest = s_chemin(end) - s_proj;
        if s_rest < 0.005 || (s_rest < 0.03 && v < 0.01), break; end
        % target point at distance L
        jt = idx;
        while jt < nP && hypot(P(jt,1) - Xe(1), P(jt,2) - Xe(2)) < o.L, jt = jt + 1; end
        dx = P(jt,1) - Xe(1); dy = P(jt,2) - Xe(2);
        alpha = atan2(sin(atan2(dy, dx) - Xe(3)), cos(atan2(dy, dx) - Xe(3)));
        Ld = max(hypot(dx, dy), 1e-3);
        kappa = 2*sin(alpha)/Ld;
        % target speed: zone, turn (a_lat <= a_max), stop at the goal
        v_zone = o.v_couloir; if o.zone_soins(Xe(1), Xe(2)), v_zone = o.v_soins; end
        % the profile is read ahead to make up for the delay of the speed loop
        d_ant = v*(o.tau_v + o.a_frein/o.j_lim);
        v_des = min([v_zone, interp1(s_chemin, v_prof, min(s_proj + d_ant, s_chemin(end))), ...
                     sqrt(2*o.a_frein*s_rest)]);
        % sideways acceleration: target v^2*kappa, limited by a_lat_max and by
        % what a_lon leaves in the norm a_max, with limited jerk like a_lon
        a_lat_plaf = min(o.a_lat_max, sqrt(max(o.a_max^2 - a_lon^2, 0)));
        a_lat_cmd = max(min(v^2*kappa, a_lat_plaf), -a_lat_plaf);
        a_lat = a_lat + max(min(a_lat_cmd - a_lat, o.j_lim*o.dt), -o.j_lim*o.dt);
        % forward acceleration available: the norm (a_lon, a_lat) stays <= a_max
        a_lon_dispo = sqrt(max(o.a_max^2 - a_lat^2, 0));
        % proportional speed loop, limited acceleration, limited jerk
        a_cmd = max(min((v_des - v)/o.tau_v, a_lon_dispo), -a_lon_dispo);
        a_lon = a_lon + max(min(a_cmd - a_lon, o.j_lim*o.dt), -o.j_lim*o.dt);
        v = max(v + a_lon*o.dt, 0);
        if v > o.v_min_lat
            w = a_lat/v;                       % a_lat = v*w: limited sideways jerk
        else
            w = v*kappa;  a_lat = v*w;         % start and end: a_lat negligible
        end
        % wheels (inverse model, nominal radii), real robot, odometry
        q = J_inv*[v; w];
        vr = (o.r_d*q(1) + o.r_g*q(2))/2;  wr = (o.r_d*q(1) - o.r_g*q(2))/o.b;
        Xr = pas_unicycle(Xr, vr, wr, o.dt);
        Xe = pas_unicycle(Xe, v, w, o.dt);
        s_cum = s_cum + v*o.dt;
        t(k) = k*o.dt; v_h(k) = vr; wd(k) = q(1); wg(k) = q(2);
        alon(k) = (vr - vr_prec)/o.dt; alat(k) = vr*wr; vr_prec = vr;
        Xr_h(:,k) = Xr; Xe_h(:,k) = Xe; s(k) = s_cum;
    end
    n = k - 1;
    S = struct('t', t(1:n), 'v', v_h(1:n), 'wd', wd(1:n), 'wg', wg(1:n), ...
               'alon', alon(1:n), 'alat', alat(1:n), 'Xr', Xr_h(:,1:n), 'Xe', Xe_h(:,1:n), 's', s(1:n));
end

function Xn = pas_unicycle(X, v, w, dt)
% One exact integration step of the unicycle model (arc or straight segment)
    th = X(3);
    if abs(w) < 1e-9
        Xn = X + [v*dt*cos(th); v*dt*sin(th); 0];
    else
        Xn = X + [ v/w*(sin(th + w*dt) - sin(th));
                  -v/w*(cos(th + w*dt) - cos(th));
                   w*dt ];
    end
end

function d = dist_polyligne(P, Q)
% Distance of each point of Q (n x 2) to the polyline P (m x 2)
    A = P(1:end-1,:); AB = P(2:end,:) - A; L2 = sum(AB.^2, 2);
    d = zeros(size(Q,1), 1);
    for i = 1:size(Q,1)
        AQ = Q(i,:) - A;
        tt = max(0, min(1, sum(AQ.*AB, 2)./L2));
        d(i) = sqrt(min(sum((AQ - tt.*AB).^2, 2)));
    end
end

function c = collision(X, D_obs, res, r_robot, xc, yc)
% Gap between the circular footprint of the robot and the nearest real obstacle
    ix = min(max(round(X(1,:)/res + 0.5), 1), numel(xc));
    iy = min(max(round(X(2,:)/res + 0.5), 1), numel(yc));
    dist = D_obs(sub2ind(size(D_obs), iy, ix)) - res/2;   % distance to the surface of the wall
    m = dist - r_robot;
    [c.marge_min, c.kmin] = min(m);
    c.oui = any(m < 0);
    c.k1 = find(m < 0, 1);
end

function tracer_fond(ax, img, xc, yc, lieux)
    um6ss_style(ax); hold(ax, 'on'); grid(ax, 'off');
    image(ax, 'XData', [xc(1) xc(end)], 'YData', [yc(1) yc(end)], 'CData', img, 'HandleVisibility', 'off');
    for k = 1:numel(lieux)
        text(ax, lieux(k).xy(1), lieux(k).xy(2), lieux(k).nom, 'HorizontalAlignment', 'center', ...
             'FontSize', 6, 'FontName', ax.FontName, 'Color', [0.25 0.25 0.25]);
    end
    axis(ax, 'equal'); axis(ax, [0 xc(end)+xc(1) 0 yc(end)+yc(1)]);
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
end

function fleche(ax, pts, couleur, nom)
% Logistics flow: polyline with an arrow head at the end
    vis = 'on'; if isempty(nom), vis = 'off'; end
    plot(ax, pts(:,1), pts(:,2), '-', 'Color', couleur, 'LineWidth', 2.2, 'DisplayName', nom, 'HandleVisibility', vis);
    u = pts(end,:) - pts(end-1,:); u = u/norm(u); n = [-u(2) u(1)];   % triangular arrow head
    tri = [pts(end,:) + 0.9*u; pts(end,:) + 0.5*n; pts(end,:) - 0.5*n];
    patch(ax, tri(:,1), tri(:,2), couleur, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function exporter(fig, nom, larg, haut)
% Vector export at the size of the report to figures/<name>.pdf,
% decimal commas on the tick labels and in the legends.
    set(fig, 'Units', 'centimeters', 'Color', 'w');
    fig.Position(3:4) = [larg haut];
    for ax = findobj(fig, 'Type', 'axes')'
        um6ss_commas(ax);
    end
    for lg = findobj(fig, 'Type', 'legend')'
        lg.String = strrep(lg.String, '.', ',');
        lg.FontName = get(groot, 'defaultAxesFontName');
    end
    % same font everywhere, yline labels included (Helvetica otherwise)
    set(findall(fig, '-property', 'FontName'), 'FontName', get(groot, 'defaultAxesFontName'));
    exportgraphics(fig, fullfile('..', 'figures', [nom '.pdf']), ...
                   'ContentType', 'vector', 'BackgroundColor', 'white');
    fprintf('figure written: %s.pdf\n', nom);
end

function s = ternaire(c, a, b)
    if c, s = a; else, s = b; end
end
