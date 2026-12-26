function exporter_figure(fig, nom, larg, haut)
%EXPORTER_FIGURE  Export vectoriel d'une figure au format du rapport.
%   exporter_figure(fig, 'NN_nom-court', largeur_cm, hauteur_cm)
%   Ecrit ../06_rapport-final/figures/NN_nom-court.pdf (16 cm = pleine largeur),
%   avec virgules decimales sur les graduations et dans les legendes et la
%   meme police partout. Lancer depuis 03_matlab, apres style_rapport().

set(fig, 'Units', 'centimeters', 'Color', 'w');
fig.Position(3:4) = [larg haut];
for ax = findobj(fig, 'Type', 'axes')'
    um6ss_commas(ax);
end
for lg = findobj(fig, 'Type', 'legend')'
    lg.String = strrep(lg.String, '.', ',');
end
set(findall(fig, '-property', 'FontName'), 'FontName', get(groot, 'defaultAxesFontName'));
exportgraphics(fig, fullfile('..', '06_rapport-final', 'figures', [nom '.pdf']), ...
               'ContentType', 'vector', 'BackgroundColor', 'white');
fprintf('figure ecrite : %s.pdf\n', nom);
end
