function [position, velocity, acceleration] = blend(knots, t, width)
%BLEND Three-knot linear segments with parabolic blends (LSPB).
%   Rows are start, via and end. Columns are independent coordinates.
%   The middle knot is the intersection of the two constant-velocity
%   tangents. The parabolic blend generally rounds this corner.
validateattributes(knots, {'double'}, {'2d','nonempty','real','finite','nrows',3});
validateattributes(t, {'double'}, {'vector','real','finite','increasing'});
validateattributes(width, {'double'}, {'scalar','positive','finite','real'});
t = t(:);
if numel(t) < 2 || t(1) ~= 0 || width > t(end)/3
    error('stanford:Timing','Start at zero and keep the three blend windows disjoint.');
end

% Integrate three linear ramps in velocity. This keeps the phase boundaries
% and all derivatives on the same clock, including a non-grid-aligned blend.
duration = t(end);
v = diff(knots,1,1) / ((duration - width)/2);
change = [v(1,:); v(2,:) - v(1,:); -v(2,:)];
elapsed = t - [0, (duration-width)/2, duration-width];
% Snap exact phase boundaries displaced by floating-point subtraction.
tol = min(8 * eps(duration), width/4);
elapsed(abs(elapsed) <= tol) = 0;
elapsed(abs(elapsed - width) <= tol) = width;
ramp = min(max(elapsed,0),width);
position = knots(1,:) + (ramp.^2 / (2*width) + max(elapsed-width,0)) * change;
velocity = (ramp / width) * change;
% Right-hand acceleration at the phase boundaries, zero after the stop.
acceleration = double(elapsed >= 0 & elapsed < width) * change / width;
position(end,:) = knots(3,:);
velocity(end,:) = 0;
acceleration(end,:) = 0;
end
