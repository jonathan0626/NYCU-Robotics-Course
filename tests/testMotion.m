function tests = testMotion
%TESTMOTION Check the two course paths without creating graphics or files.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
testCase.TestData.motion = stanford.plan();
end

function testCoursePosesAndBranches(testCase)
run = testCase.TestData.motion;
expected = cat(3, ...
    [0 0 1 15; 1 0 0 25; 0 1 0 35; 0 0 0 1], ...
    [0 1 0 10; -1 0 0 15; 0 0 1 20; 0 0 0 1], ...
    [0 -1 0 -10; 1 0 0 30; 0 0 1 -15; 0 0 0 1]);
verifyEqual(testCase, run.targets, expected);
verifyEqual(testCase, find(run.valid(:,1)), [1; 5; 6]);
verifyEqual(testCase, find(run.valid(:,2)), [2; 5]);
verifyEqual(testCase, find(run.valid(:,3)), [3; 8]);
verifyEqual(testCase, run.branches, [1; 2; 8]);
verifyEqual(testCase, sign(run.q(:,3)), [1; 1; -1]);
verifyTrue(testCase, all(stanford.withinLimits(run.q, run.model)));
for i = 1:3
    % The wrist can use a full-turn equivalent inside the sixth joint's range.
    verifyEqual(testCase, stanford.forward(run.q(i,:), run.model), ...
        expected(:,:,i), 'AbsTol', 1e-10);
end
% At the north ZYZ pole, the two opposed yaw targets must stay distinct.
verifyEqual(testCase, stanford.zyz(expected(1:3,1:3,2)), [0 0 -90], 'AbsTol', 1e-10);
verifyEqual(testCase, stanford.zyz(expected(1:3,1:3,3)), [0 0 90], 'AbsTol', 1e-10);
end

function testPathsStartAndStop(testCase)
run = testCase.TestData.motion;
verifyEqual(testCase, run.t, (0:500).' / 500, 'AbsTol', 1e-14);
for name = ["joint", "cartesian"]
    path = run.(name);
    verifySize(testCase, path.q, [501, 6]);
    verifyEqual(testCase, stanford.forward(path.q(1,:), run.model), ...
        run.targets(:,:,1), 'AbsTol', 1e-10);
    verifyEqual(testCase, stanford.forward(path.q(end,:), run.model), ...
        run.targets(:,:,3), 'AbsTol', 1e-10);
    verifyEqual(testCase, path.velocity([1 end],:), ...
        zeros(2, size(path.velocity,2)), 'AbsTol', 1e-10);
    % Check actual joint travel, including any unwanted 360-degree jumps.
    verifyLessThan(testCase, max(abs(diff(path.q)), [], 'all'), 1);
    verifyEqual(testCase, path.distance, sum(vecnorm(diff(path.xyz), 2, 2)), 'AbsTol', 1e-10);
end
verifyTrue(testCase, all(run.joint.inLimits));
% The middle knot is a tangent intersection, not an interpolation constraint.
verifyEqual(testCase, run.cartesian.xyz(251,:), [9.0625, 16.5625, 18.75], 'AbsTol', 1e-10);
end

function testCartesianPoseResiduals(testCase)
run = testCase.TestData.motion;
c = run.cartesian;
targets = [15 25 35 0 90 90; 10 15 20 0 0 -90; -10 30 -15 0 0 90];
pose = stanford.blend(targets, run.t, 0.2);
verifyEqual(testCase, c.requested, pose, 'AbsTol', 1e-10);
verifyEqual(testCase, c.xyz, pose(:,1:3), 'AbsTol', 1e-10);
residual = zeros(numel(run.t), 2);
for i = 1:numel(run.t)
    T = stanford.forward(c.q(i,:), run.model);
    residual(i,1) = norm(T(1:3,4) - pose(i,1:3).');
    residual(i,2) = norm(T(1:3,1:3) - stanford.fromZYZ(pose(i,4:6)), 'fro');
end
verifyLessThan(testCase, max(residual(:,1)), 1e-9);
verifyLessThan(testCase, max(residual(:,2)), 1e-10);
end

function testCartesianLimitDisclosure(testCase)
run = testCase.TestData.motion;
c = run.cartesian;
verifyEqual(testCase, c.branch, 5);
verifyGreaterThan(testCase, min(c.q(:,3)), 0);
verifyEqual(testCase, nnz(~c.inLimits), 117);
verifyEqual(testCase, min(c.branchCounts), nnz(~c.inLimits));
verifyEqual(testCase, run.t(~c.inLimits), (384:500).' / 500, 'AbsTol', 1e-14);
verifyEqual(testCase, find(any(c.excess > 0, 1)), 5);
verifyEqual(testCase, c.excess(:,5), max(c.q(:,5) - 100, 0), 'AbsTol', 1e-10);
end

function testNonAlignedSampling(testCase)
% The four interior phase boundaries land strictly between samples.
run = stanford.plan(1/113);
verifySize(testCase, run.t, [114, 1]);
verifyEqual(testCase, run.t([1 end]), [0; 1]);
for name = ["joint", "cartesian"]
    path = run.(name);
    if name == "joint"
        position = path.q;
    else
        position = path.xyz;
    end
    % Centered differences are exact on constant-acceleration subintervals.
    inside = min(abs(run.t - [0.2 0.4 0.6 0.8]), [], 2) > 1/113;
    idx = find(inside & run.t > 0 & run.t < 1);
    velocity = (position(idx+1,:) - position(idx-1,:)) * (113/2);
    acceleration = (path.velocity(idx+1,:) - path.velocity(idx-1,:)) * (113/2);
    verifyEqual(testCase, path.velocity(idx,:), velocity, 'AbsTol', 1e-8);
    verifyEqual(testCase, path.acceleration(idx,:), acceleration, 'AbsTol', 1e-8);
end
end

function testBlendTransitions(testCase)
knots = [0 1; 4 -1; 2 3];
v = diff(knots) / 0.4;
% Compare each boundary to the adjacent quadratic arcs on both sides.
edges = [0.2 0.4 0.6 0.8];
h = 1e-5;
t = [0, reshape([edges-h; edges; edges+h], 1, []), 1];
[p, speed, acc] = stanford.blend(knots, t, 0.2);
idx = (3:3:12).';
right = [0 0; v(2,:) - v(1,:); 0 0; -v(2,:)] / 0.2;
verifyEqual(testCase, acc(idx,:), right, 'AbsTol', 1e-10);
for side = [-1, 1]
    delta = side * h;
    a = acc(idx+side,:);
    verifyEqual(testCase, speed(idx+side,:), speed(idx,:) + delta*a, 'AbsTol', 1e-10);
    expected = p(idx,:) + delta*speed(idx,:) + 0.5*delta^2*a;
    verifyEqual(testCase, p(idx+side,:), expected, 'AbsTol', 1e-10);
end
end

function testInvalidTiming(testCase)
verifyError(testCase, @() stanford.plan(0.03), 'stanford:Sampling');
verifyError(testCase, @() stanford.plan(0.5), 'stanford:Sampling');
verifyError(testCase, @() stanford.plan(1e-6), 'stanford:Sampling');
verifyError(testCase, @() stanford.blend([1; 2; 3], [0.1 1], 0.2), 'stanford:Timing');
verifyError(testCase, @() stanford.blend([1; 2; 3], [0 1], 0.4), 'stanford:Timing');
end
