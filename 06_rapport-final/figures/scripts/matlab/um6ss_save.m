function um6ss_save(fig, name, width)
%UM6SS_SAVE  Export a figure as figures/<name>.pdf, vector, at report size.
%   um6ss_save(gcf, "02_signal-brut", "full")  16 x 6.6 cm, full text width
%   um6ss_save(gcf, "03_avant", "half")        7.6 x 6.1 cm, one of two side by side
%
%   The figure is resized first, then decimal commas are applied to every
%   axes (um6ss_commas), then it is exported.

if nargin < 3, width = "full"; end
if string(width) == "half"
    sizeCm = [7.6 6.1];
else
    sizeCm = [16 6.6];
end
set(fig, "Units", "centimeters", "Color", "w");
fig.Position(3:4) = sizeCm;
for ax = findobj(fig, "Type", "axes")'
    um6ss_commas(ax);
end
here = fileparts(mfilename("fullpath"));                     % figures/scripts/matlab
target = fullfile(here, "..", "..", string(name) + ".pdf");  % figures/<name>.pdf
exportgraphics(fig, target, "ContentType", "vector", "BackgroundColor", "none");
fprintf("wrote figures/%s.pdf\n", name);
end
