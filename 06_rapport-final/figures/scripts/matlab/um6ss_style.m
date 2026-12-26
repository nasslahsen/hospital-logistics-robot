function um6ss_style(ax)
%UM6SS_STYLE  Apply the UM6SS report style to MATLAB axes.
%   um6ss_style(gca) sets the palette as colour order (pblue, pgreen,
%   porange, pviolet, pcoral, pteal, pmauve, ptaupe, pgrey, pyellow), a
%   serif font close to the report's, 9 pt text, a light grid, no top or
%   right axis lines and outward ticks. Call it after plotting, then
%   um6ss_commas(ax) for decimal commas and um6ss_save(fig, "NN_nom", "full").
%
%   Add this folder to the path first:
%       addpath(fullfile("figures", "scripts", "matlab"))

if nargin < 1, ax = gca; end

palette = [0.247 0.447 0.667    % pblue
           0.392 0.647 0.514    % pgreen
           0.941 0.561 0.333    % porange
           0.471 0.463 0.678    % pviolet
           0.929 0.494 0.443    % pcoral
           0.337 0.690 0.710    % pteal
           0.690 0.482 0.596    % pmauve
           0.561 0.482 0.416    % ptaupe
           0.506 0.522 0.533    % pgrey
           0.953 0.729 0.290];  % pyellow

% Serif font closest to the report's Latin Modern that is installed.
installed = listfonts;
font = "Times New Roman";
for candidate = ["Latin Modern Roman", "LM Roman 10", "CMU Serif", "Cambria"]
    if any(strcmpi(installed, candidate)), font = candidate; break; end
end

set(ax, "ColorOrder", palette, "FontName", font, "FontSize", 8, ...
    "LineWidth", 0.6, "TickDir", "out", "Box", "off", ...
    "XColor", [0.333 0.333 0.333], "YColor", [0.333 0.333 0.333], ...
    "XGrid", "on", "YGrid", "on", "GridColor", [0.89 0.89 0.90], ...
    "GridAlpha", 1, "GridLineStyle", "-", "Layer", "bottom");
ax.XLabel.FontSize = 9;  ax.YLabel.FontSize = 9;
ax.XLabel.Color = [0.133 0.133 0.133];  ax.YLabel.Color = [0.133 0.133 0.133];
lines = findobj(ax, "Type", "line");
set(lines, "LineWidth", 1.4);
lgd = ax.Legend;
if ~isempty(lgd)
    set(lgd, "Box", "off", "FontSize", 8, "FontName", font);
end
end
