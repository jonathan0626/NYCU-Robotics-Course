function [T, origins, J] = forward(q, m)
%FORWARD Tool transform and 3-by-7 frame origins, including the base.
%   q = [theta1 theta2 d3 theta4 theta5 theta6]. Angles are in degrees.
%   Out-of-limit values are accepted so every IK branch can be checked.
%   Optional 6-by-6 geometric Jacobian J maps rates to [v; omega] at the
%   tool origin, expressed in the base frame. Use radians/s for revolute
%   rates and omega, and m.unit/s for the slide rate and linear velocity.
if nargin < 2
    m = stanford.model();
end
validateattributes(q, {'numeric'}, {'real', 'finite', 'vector', 'numel', 6});
q = double(q(:).');

% Standard DH convention. All link lengths a are zero, and joint 3 slides.
theta = q;
theta(3) = 0;
d = [0, m.d2, q(3), 0, 0, 0];
alpha = [-90, 90, 0, -90, 90, 0];
c = cosd(theta);
s = sind(theta);
ca = cosd(alpha);
sa = sind(alpha);

T = eye(4);
origins = zeros(3, 7);
if nargout >= 3
    z = zeros(3, 6);
end
for k = 1:6
    if nargout >= 3
        z(:,k) = T(1:3,3);  % Joint k acts along the preceding frame's Z axis.
    end
    A = [c(k), -s(k)*ca(k),  s(k)*sa(k), 0;
         s(k),  c(k)*ca(k), -c(k)*sa(k), 0;
            0,        sa(k),       ca(k), d(k);
            0,            0,           0, 1];
    T = T * A;
    origins(:,k+1) = T(1:3,4);
end

if nargout >= 3
    revolute = [1 2 4 5 6];
    arms = T(1:3,4) - origins(:,revolute);
    J = zeros(6, 6);
    J(:,revolute) = [cross(z(:,revolute), arms, 1); z(:,revolute)];
    J(1:3,3) = z(:,3);  % The prismatic joint contributes no angular velocity.
end
end
