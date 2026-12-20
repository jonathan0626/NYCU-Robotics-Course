function [T, origins] = forward(q, m)
%FORWARD Tool transform and 3-by-7 frame origins, including the base.
%   q = [theta1 theta2 d3 theta4 theta5 theta6]. Angles are in degrees.
%   Out-of-limit values are accepted so every IK branch can be checked.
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
for k = 1:6
    A = [c(k), -s(k)*ca(k),  s(k)*sa(k), 0;
         s(k),  c(k)*ca(k), -c(k)*sa(k), 0;
            0,        sa(k),       ca(k), d(k);
            0,            0,           0, 1];
    T = T * A;
    origins(:,k+1) = T(1:3,4);
end
end
