function export_figure(fig, nom, larg, haut)
%EXPORTER_FIGURE  Exports a figure as a vector PDF in the format of the report.
%   export_figure(fig, 'NN_short-name', width_cm, height_cm)
%   Writes ../figures/NN_short-name.pdf (16 cm = full width),
%   with decimal commas on the tick labels and in the legends and the
%   same font everywhere. Run from the matlab folder, after report_style().

set(fig, 'Units', 'centimeters', 'Color', 'w');
fig.Position(3:4) = [larg haut];
for ax = findobj(fig, 'Type', 'axes')'
    um6ss_commas(ax);
end
for lg = findobj(fig, 'Type', 'legend')'
    lg.String = strrep(lg.String, '.', ',');
end
set(findall(fig, '-property', 'FontName'), 'FontName', get(groot, 'defaultAxesFontName'));
exportgraphics(fig, fullfile('..', 'figures', [nom '.pdf']), ...
               'ContentType', 'vector', 'BackgroundColor', 'white');
fprintf('figure written: %s.pdf\n', nom);
end
