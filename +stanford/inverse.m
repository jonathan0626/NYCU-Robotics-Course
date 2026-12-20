function [Q, valid, labels] = inverse(T, m)
%INVERSE Solve all eight analytic branches and check the model's limits.
%   Each row is [theta1 theta2 d3 theta4 theta5 theta6] in degrees and m.unit.
%   Branch signs select the radial projection r, extension d3 and wrist bend.
%   At singularities multiple rows can represent the same configuration.
if nargin < 2
    m = stanford.model();
end
validateattributes(T, {'numeric'}, {'real', 'finite', 'size', [4, 4]});
T = double(T);
if norm(T(4,:) - [0, 0, 0, 1], inf) > 1e-10
    error('stanford:Transform', 'The last row of T must be [0 0 0 1].');
end

p = T(1:3,4);
radius = hypot(p(1), p(2));
gap = radius - m.d2;
tolerance = 32 * eps(max(radius, m.d2));
if gap < -tolerance
    error('stanford:Unreachable', 'Target lies inside the shoulder offset cylinder.');
elseif abs(gap) <= tolerance
    gap = 0;
end
rho = sqrt(gap) * sqrt(radius + m.d2);
extension = hypot(rho, p(3));

Q = zeros(8, 6);
labels = ["(+r,+d3,+q5)"; "(+r,+d3,-q5)"; "(+r,-d3,+q5)"; "(+r,-d3,-q5)";
          "(-r,+d3,+q5)"; "(-r,+d3,-q5)"; "(-r,-d3,+q5)"; "(-r,-d3,-q5)"];
k = 1;
for r = [rho, -rho]
    q1 = atan2d(p(2), p(1)) - atan2d(m.d2, r);
    for direction = [1, -1]
        d3 = direction * extension;
        % With zero extension the position leaves q2 unconstrained.
        q2 = 0;
        if extension > 0
            q2 = atan2d(direction * r, direction * p(3));
        end
        R03 = stanford.fromZYZ([q1, q2, 0]);
        wrist = stanford.zyz(R03.' * T(1:3,1:3));
        flipped = [wrist(1) + 180, -wrist(2), wrist(3) + 180];
        if wrist(2) == 0 || wrist(2) == 180
            flipped = wrist;
        end
        Q(k,:) = [q1, q2, d3, wrist];
        Q(k+1,:) = [q1, q2, d3, flipped];
        k = k + 2;
    end
end

angles = [1, 2, 4, 5, 6];
Q(:,angles) = mod(Q(:,angles) + 180, 360) - 180;
valid = stanford.withinLimits(Q, m);
end
