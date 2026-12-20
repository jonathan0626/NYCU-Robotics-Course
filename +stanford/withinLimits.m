function [valid, excess] = withinLimits(Q, m)
%WITHINLIMITS Test joint rows and quantify travel outside each allowed range.
%   excess has the same shape and units as Q. Roundoff up to 1e-9 is ignored.
if nargin < 2
    m = stanford.model();
end
validateattributes(Q, {'numeric'}, {'real', 'finite', '2d', 'ncols', 6});
Q = double(Q);
excess = max(m.limits(:,1).' - Q, Q - m.limits(:,2).');
excess(excess <= 1e-9) = 0;
valid = all(excess == 0, 2);
end
