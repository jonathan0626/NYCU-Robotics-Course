function result = plan(dt)
%PLAN Compare joint and Cartesian motion for the one-second course problem.
%   result = stanford.plan() samples both trajectories every 2 ms.
%   All linear values are in centimetres and all angles are in degrees.
if nargin < 1
    dt = 0.002;
end
validateattributes(dt, {'double'}, {'scalar','real','finite','positive'});
count = round(1/dt);
if count < 10 || count > 1e5 || abs(count*dt - 1) > 1e-12
    error('stanford:Sampling','Use a sample interval that divides one second into 10 to 100000 steps.');
end
result = stanford.waypoints();
result.t = linspace(0,1,count+1).';
result.width = 0.2;
m = result.model;
[j.q, j.velocity, j.acceleration] = stanford.blend(result.q, result.t, result.width);
result.joint = evaluate(j, m);

% Interpolate the original XYZ + ZYZ coordinates. For this assignment the
% two exact half-turns retain the sign of the canonical Euler differences.
knots = zeros(3,6);
for i = 1:3
    T = result.targets(:,:,i);
    knots(i,:) = [T(1:3,4).', stanford.zyz(T(1:3,1:3))];
end
[pose, v, a] = stanford.blend(knots, result.t, result.width);
c.velocity = v(:,1:3);
c.acceleration = a(:,1:3);
c.requested = pose;
[c.q, c.branch, c.branchCounts] = cartesianIK(pose, m);
result.cartesian = evaluate(c, m);
end

function [selected, branch, violations] = cartesianIK(pose, m)
% Compare complete IK tracks. Never change assembly mode to hide a violation.
n = size(pose,1);
tracks = zeros(n,6,8);
for i = 1:n
    T = [stanford.fromZYZ(pose(i,4:6)), pose(i,1:3).'; 0 0 0 1];
    choices = stanford.inverse(T, m);
    tracks(i,:,:) = permute(choices,[3 2 1]);
end

span = diff(m.limits,1,2).';
angular = [1 2 4 5 6];
scores = inf(8,3);
for k = 1:8
    Q = tracks(:,:,k);
    Q(:,angular) = rad2deg(unwrap(deg2rad(Q(:,angular)),[],1));
    travel = sum((diff(Q)./span).^2,'all');
    % For the wide wrist axis also test an overall extra negative/positive turn.
    for offset = [0 -360 360]
        trial = Q;
        trial(:,6) = Q(:,6) + offset;
        [ok, excess] = stanford.withinLimits(trial,m);
        score = [nnz(~ok), sum((excess./span).^2,'all'), travel];
        first = find(score ~= scores(k,:),1);
        if ~isempty(first) && score(first) < scores(k,first)
            scores(k,:) = score;
            tracks(:,:,k) = trial;
        end
    end
end
[~, order] = sortrows(scores);
branch = order(1);
selected = tracks(:,:,branch);
violations = scores(:,1);
end

function path = evaluate(path, m)
% Both comparisons use FK for the plotted points, even on the Cartesian path.
n = size(path.q,1);
path.xyz = zeros(n,3);
path.rotation = zeros(3,3,n);
path.shoulder = zeros(n,3);
for i = 1:n
    [T, origins] = stanford.forward(path.q(i,:),m);
    path.xyz(i,:) = T(1:3,4).';
    path.rotation(:,:,i) = T(1:3,1:3);
    path.shoulder(i,:) = origins(:,3).';
end
[path.inLimits, path.excess] = stanford.withinLimits(path.q,m);
path.distance = sum(vecnorm(diff(path.xyz),2,2));
end
