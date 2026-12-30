function [palette, arc_n] = report_style()
%STYLE_RAPPORT  Shared style of the report figures (call it at the start of a script).
%   [palette, arc_n] = report_style();
%   palette: colours by role, to use in this order
%             1 blue, 2 green, 3 orange, 4 violet, 5 coral, 6 teal,
%             7 mauve, 8 taupe, 9 grey, 10 yellow
%   arc_n(n): n colours spread over the rainbow (blue -> violet), for
%             an ordered series of curves (several values of a parameter)
%
%   Also sets the font (serif) and the default colour order.
%   Then export with export_figure(fig, 'NN_name', width_cm, height_cm).

addpath('style');   % um6ss_commas
arc = [0.227 0.435 0.753; 0.176 0.690 0.710; 0.302 0.682 0.431; 0.949 0.710 0.188;
       0.949 0.529 0.231; 0.902 0.361 0.353; 0.525 0.408 0.761];   % palette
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
