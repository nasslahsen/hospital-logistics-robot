function [palette, arc_n] = style_rapport()
%STYLE_RAPPORT  Style commun des figures du rapport (a appeler en debut de script).
%   [palette, arc_n] = style_rapport();
%   palette : couleurs par role, a utiliser dans cet ordre
%             1 bleu, 2 vert, 3 orange, 4 violet, 5 corail, 6 sarcelle,
%             7 mauve, 8 taupe, 9 gris, 10 jaune
%   arc_n(n): n couleurs espacees dans l'arc-en-ciel (bleu -> violet), pour
%             une serie de courbes ordonnees (ex. plusieurs valeurs d'un parametre)
%
%   Regle aussi la police (serif) et l'ordre des couleurs par defaut.
%   Exporter ensuite avec exporter_figure(fig, 'NN_nom', largeur_cm, hauteur_cm).

addpath(fullfile('..', '06_rapport-final', 'figures', 'scripts', 'matlab'));   % um6ss_commas
arc = [0.227 0.435 0.753; 0.176 0.690 0.710; 0.302 0.682 0.431; 0.949 0.710 0.188;
       0.949 0.529 0.231; 0.902 0.361 0.353; 0.525 0.408 0.761];   % palette A++
palette = [arc([1 3 5 7 6 2],:); 0.690 0.482 0.596; 0.561 0.482 0.416; ...
           0.506 0.522 0.533; arc(4,:)];
arc_n = @(n) arc(round(linspace(1, size(arc,1), n)),:);

police = 'Times New Roman';
for cand = {'Latin Modern Roman', 'LM Roman 10', 'CMU Serif', 'Cambria'}
    if any(strcmpi(listfonts, cand{1})), police = cand{1}; break; end
end
set(groot, 'defaultAxesColorOrder', palette, 'defaultAxesFontName', police, ...
    'defaultTextFontName', police, 'defaultAxesFontSize', 8, ...
    'defaultAxesTickDir', 'out', 'defaultAxesBox', 'off', ...
    'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on', ...
    'defaultAxesGridColor', [0.89 0.89 0.90], 'defaultLegendBox', 'off');
end
