function um6ss_commas(ax)
%UM6SS_COMMAS  Decimal commas on the numeric tick labels: 0,5 rather than 0.5.
%   um6ss_save calls it after giving the figure its final size, so a plot
%   script normally does not need it. It fixes both the tick positions and
%   their labels (labels alone would no longer match if the axes were
%   resized afterwards). Category axes are left alone.

if nargin < 1, ax = gca; end
drawnow
rulers = [ax.XAxis, ax.YAxis];
for r = rulers
    if isa(r, "matlab.graphics.axis.decorator.NumericRuler") && r.Scale == "linear"
        ticks = r.TickValues;
        r.TickValues = ticks;                                  % freeze positions
        r.TickLabels = strrep(compose("%g", ticks), ".", ","); % then labels
    end
end
end
