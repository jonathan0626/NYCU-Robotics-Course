function [Q, valid, labels] = inverse(T, m)
%INVERSE Solve eight analytic branches for each 4-by-4 transform page.
%   Q is 8-by-6-by-N in degrees and model units. valid is 8-by-N.
%   Rows follow signed radial projection, extension and wrist bend.
%   At singularities multiple rows may describe the same configuration.
%   When d3 = 0, the +r rows keep a neutral shoulder. The -r rows can
%   use a different shoulder angle to bring the wrist within its limits.
if nargin < 2
    m = stanford.model();
end
validateattributes(T, {'numeric'}, {'real','finite','nonempty'});
if size(T,1) ~= 4 || size(T,2) ~= 4 || ndims(T) > 3
    error('stanford:Transform','Expected a 4-by-4 pose or stack of poses.');
end
T = double(T);
if any(abs(T(4,:,:) - [0 0 0 1]) > 1e-10,'all')
    error('stanford:Transform','The last row of each transform must be [0 0 0 1].');
end
n = size(T,3);
p = reshape(T(1:3,4,:),3,n).';
radius = hypot(p(:,1),p(:,2));
gap = radius - m.d2;
tolerance = 32 * eps(max(radius,m.d2));
bad = find(gap < -tolerance,1);
if ~isempty(bad)
    error('stanford:Unreachable','Target %d lies inside the shoulder offset cylinder.',bad);
end
gap(abs(gap) <= tolerance) = 0;
rho = sqrt(gap) .* sqrt(radius + m.d2);
extension = hypot(rho,p(:,3));
folded = extension == 0;

% Each column of the outer loop handles the full trajectory on one side.
tracks = zeros(n,6,8);
k = 1;
for side = [1 -1]
    r = side*rho;
    q1 = atan2d(p(:,2),p(:,1)) - atan2d(m.d2,r);
    atZero = 0;
    if side < 0 && any(folded)
        atZero = foldedShoulder(q1(folded),T(1:3,3,folded),m);
    end
    for direction = [1 -1]
        d3 = direction * extension;
        q2 = atan2d(direction*r,direction*p(:,3));
        q2(folded) = atZero;
        R03 = stanford.fromZYZ([q1, q2, zeros(n,1)]);
        wrist = stanford.zyz(pagemtimes(R03,'transpose',T(1:3,1:3,:),'none'));
        flipped = [wrist(:,1)+180, -wrist(:,2), wrist(:,3)+180];
        pole = wrist(:,2) == 0 | wrist(:,2) == 180;
        flipped(pole,:) = wrist(pole,:);
        tracks(:,:,k) = [q1, q2, d3, wrist];
        tracks(:,:,k+1) = [q1, q2, d3, flipped];
        k = k + 2;
    end
end
angles = [1 2 4 5 6];
tracks(:,angles,:) = mod(tracks(:,angles,:)+180,360)-180;
Q = permute(tracks,[3 2 1]);
if nargout > 1
    rows = reshape(permute(Q,[1 3 2]),[],6);
    valid = reshape(stanford.withinLimits(rows,m),8,n);
end
if nargout > 2
    labels = ["(+r,+d3,+q5)"; "(+r,+d3,-q5)"; "(+r,-d3,+q5)"; "(+r,-d3,-q5)";
              "(-r,+d3,+q5)"; "(-r,+d3,-q5)"; "(-r,-d3,+q5)"; "(-r,-d3,-q5)"];
end
end

function q2 = foldedShoulder(q1,toolZ,m)
% With zero extension the tool position is independent of q2. In the
% yaw-adjusted frame, cos(q5) = x*sin(q2) + z*cos(q2). Point the slide
% along the projected tool Z axis, clamping to the nearest shoulder bound.
z = reshape(toolZ,3,[]).';
x = cosd(q1).*z(:,1) + sind(q1).*z(:,2);
q2 = min(max(atan2d(x,z(:,3)),m.limits(2,1)),m.limits(2,2));
% Keep the canonical rows if the neutral wrist is already in range.
q2(z(:,3) >= cosd(m.limits(5,2) + 1e-9)) = 0;
end
