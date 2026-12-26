%% demo.m
% Demo de l'oral : animation de l'essai 1 sur le plan, video de secours
% Le robot va de la salle d'accouchement au laboratoire sur le plan de Kenitra ;
% a droite : sa vitesse, les vitesses des roues et l'acceleration de la charge.
%
% Lancer depuis 03_matlab, apres trajectoire.m (qui ecrit T2_resultats.mat).
%   acceleration : facteur de temps (4 : la mission de 64 s dure 16 s)
%   enregistrer  : true ecrit aussi ../07_presentation/demo_trajet.mp4,
%                  video de secours si MATLAB ne marche pas le jour de l'oral.

acceleration = 4;
if ~exist('enregistrer', 'var'), enregistrer = true; end

close all;
run('parametres.m')
palette = style_rapport();
R = load(fullfile('..', '05_ma-partie_T1-T2', 'notes', 'T2_resultats.mat'));
S = R.S1;
r_robot = 0.35;                                   % comme trajectoire.m

% Plan : grille d'occupation au pas de 0,1 m (noir = occupe), comme trajectoire.m
G = imread(fullfile('carte', 'kenitra_grille.png'));
if size(G,3) > 1, G = G(:,:,1); end
res = 0.10;
occ = flipud(G < 128);
[Ny, Nx] = size(occ); Lx = Nx*res; Ly = Ny*res;
couloir = @(x,y) (x >= 20.9 & x <= 38.7 & y >= 15.0 & y <= 17.8) | ...
                 (x >= 38.5 & x <= 41.4 & y <= 17.8);

fig = figure('Color', 'w', 'Units', 'pixels', 'Position', [40 40 1280 720]);
tl  = tiledlayout(fig, 3, 5, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- carte
axc = nexttile(tl, 1, [3 2]); hold(axc, 'on');
fond = ones(Ny, Nx, 3)*0.97;
for c = 1:3
    canal = fond(:,:,c); canal(occ) = 0.35; fond(:,:,c) = canal;
end
image(axc, 'XData', [res/2 Lx-res/2], 'YData', [res/2 Ly-res/2], 'CData', fond);
axc.YDir = 'normal'; axis(axc, 'equal');
xx = [R.P(:,1); S.Xr(1,:)']; yy = [R.P(:,2); S.Xr(2,:)'];
axis(axc, [min(xx)-3 max(xx)+3 min(yy)-3 max(yy)+3]);
axc.XGrid = 'off'; axc.YGrid = 'off'; axc.Box = 'on';
xlabel(axc, 'x [m]'); ylabel(axc, 'y [m]');
plot(axc, R.P(:,1), R.P(:,2), '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1);
plot(axc, R.P(1,1), R.P(1,2), 'o', 'MarkerSize', 9, 'MarkerFaceColor', palette(2,:), 'MarkerEdgeColor', 'k');
plot(axc, R.P(end,1), R.P(end,2), 's', 'MarkerSize', 9, 'MarkerFaceColor', palette(5,:), 'MarkerEdgeColor', 'k');
text(axc, R.P(1,1)+0.7, R.P(1,2)+0.6, 'Départ : salle d''accouchement', 'FontSize', 11, 'BackgroundColor', 'w', 'Margin', 1);
text(axc, R.P(end,1)-0.8, R.P(end,2), 'Arrivée : laboratoire', 'FontSize', 11, 'BackgroundColor', 'w', 'Margin', 1, 'HorizontalAlignment', 'right');
trace  = plot(axc, NaN, NaN, '-', 'Color', palette(1,:), 'LineWidth', 2.2);
caisse = patch(axc, NaN, NaN, palette(1,:), 'FaceAlpha', 0.9, 'EdgeColor', 'k');
nez    = plot(axc, NaN, NaN, '-', 'Color', 'w', 'LineWidth', 2.5);
titre  = title(axc, '', 'FontWeight', 'normal', 'FontSize', 13);

% --- graphiques temporels (courbe complete en gris, partie parcourue en couleur)
gris = [0.85 0.85 0.85];
axv = nexttile(tl, 3, [1 3]); hold(axv, 'on');
plot(axv, S.t, S.v, 'Color', gris, 'LineWidth', 1);
yline(axv, [v_soins v_couloir], ':', 'Color', [0.4 0.4 0.4]);
lv = plot(axv, NaN, NaN, 'Color', palette(1,:), 'LineWidth', 1.8);
ylabel(axv, 'v [m/s]'); ylim(axv, [0 1.15]);
title(axv, 'Vitesse du robot', 'FontWeight', 'normal', 'FontSize', 11);

axw = nexttile(tl, 8, [1 3]); hold(axw, 'on');
plot(axw, S.t, S.wd, 'Color', gris); plot(axw, S.t, S.wg, 'Color', gris);
lwd = plot(axw, NaN, NaN, 'Color', palette(1,:), 'LineWidth', 1.5);
lwg = plot(axw, NaN, NaN, 'Color', palette(3,:), 'LineWidth', 1.5);
ylabel(axw, '\omega [rad/s]');
title(axw, 'Roues : droite (bleu), gauche (orange)', 'FontWeight', 'normal', 'FontSize', 11);

anorme = hypot(S.alon, S.alat);
axa = nexttile(tl, 13, [1 3]); hold(axa, 'on');
plot(axa, S.t, anorme, 'Color', gris);
yline(axa, a_max, '--', 'Color', [0.4 0.4 0.4]);
la = plot(axa, NaN, NaN, 'Color', palette(5,:), 'LineWidth', 1.5);
ylabel(axa, '|a| [m/s^2]'); xlabel(axa, 't [s]'); ylim(axa, [0 0.36]);
title(axa, 'Accélération de la charge (limite 0,3 m/s^2)', 'FontWeight', 'normal', 'FontSize', 11);
for ax = [axv axw axa], xlim(ax, [0 S.t(end)]); um6ss_commas(ax); end
um6ss_commas(axc);
for ax = [axc axv axw axa], ax.Toolbar.Visible = 'off'; disableDefaultInteractivity(ax); end

% --- animation
d = r_robot;                                       % emprise carree de 0,70 m
coins = [-d -d; d -d; d d; -d d]';
fps = 30; dt = S.t(2) - S.t(1);
pas = max(1, round(acceleration/(fps*dt)));
if enregistrer
    video = VideoWriter(fullfile('..', '07_presentation', 'demo_trajet.mp4'), 'MPEG-4');
    video.FrameRate = fps; video.Quality = 95; open(video);
end
N = numel(S.t);
for k = unique([1:pas:N, N])
    x = S.Xr(1,k); y = S.Xr(2,k); th = S.Xr(3,k);
    pc = [cos(th) -sin(th); sin(th) cos(th)]*coins + [x; y];
    set(caisse, 'XData', pc(1,:), 'YData', pc(2,:));
    set(nez, 'XData', x + [0 0.9*d*cos(th)], 'YData', y + [0 0.9*d*sin(th)]);
    set(trace, 'XData', S.Xr(1,1:k), 'YData', S.Xr(2,1:k));
    if couloir(x, y), zone = 'couloir (1 m/s max)'; else, zone = 'zone de soins (0,3 m/s max)'; end
    titre.String = strrep(sprintf('t = %4.1f s     v = %4.2f m/s     %s', S.t(k), S.v(k), zone), '.', ',');
    set(lv,  'XData', S.t(1:k), 'YData', S.v(1:k));
    set(lwd, 'XData', S.t(1:k), 'YData', S.wd(1:k));
    set(lwg, 'XData', S.t(1:k), 'YData', S.wg(1:k));
    set(la,  'XData', S.t(1:k), 'YData', anorme(1:k));
    drawnow;
    if enregistrer
        writeVideo(video, getframe(fig));
    else
        pause(1/fps);
    end
end
if enregistrer
    close(video);
    fprintf('video ecrite : 07_presentation/demo_trajet.mp4 (%d images)\n', numel(unique([1:pas:N, N])));
end
