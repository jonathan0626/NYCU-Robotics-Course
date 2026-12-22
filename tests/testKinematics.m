function tests = testKinematics
%TESTKINEMATICS Numerical and boundary checks for both course models.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
end

function testFixedDHTransform(testCase)
m = stanford.model('in');
[T, origins] = stanford.forward([90, 90, 12, 0, -90, 0], m);
expected = [0, -1, 0, -6.375; 1, 0, 0, 12; 0, 0, 1, 0; 0, 0, 0, 1];
verifyEqual(testCase, T, expected, 'AbsTol', 1e-12);
verifySize(testCase, origins, [3, 7]);
verifyEqual(testCase, origins(:,1:2), zeros(3, 2));
verifyEqual(testCase, origins(:,3), [-6.375; 0; 0], 'AbsTol', 1e-12);
verifyEqual(testCase, origins(:,4:7), repmat(T(1:3,4), 1, 4), 'AbsTol', 1e-12);
end

function testUnits(testCase)
cm = stanford.model();
inches = stanford.model("in");
verifyEqual(testCase, cm.unit, 'cm');
verifyEqual(testCase, cm.d2, 16.1925, 'AbsTol', 1e-12);
verifyEqual(testCase, cm.limits(3,:), [-76.2, 76.2], 'AbsTol', 1e-12);
verifyEqual(testCase, inches.limits(3,:), [-30, 30]);
q = [20, 30, -17, 60, 12, -120];
T1 = stanford.forward(q, inches);
q(3) = q(3) * 2.54;
T2 = stanford.forward(q, cm);
T1(1:3,4) = T1(1:3,4) * 2.54;
verifyEqual(testCase, T2, T1, 'AbsTol', 1e-12);
verifyError(testCase, @() stanford.model('mm'), 'stanford:Unit');
end

function testCourseBranchOrder(testCase)
A = [0, 0, 1, 15; 1, 0, 0, 25; 0, 1, 0, 35; 0, 0, 0, 1];
[Q, valid, labels] = stanford.inverse(A);
verifySize(testCase, labels, [8, 1]);
verifyEqual(testCase, numel(unique(labels)), 8);
verifyEqual(testCase, find(valid), [1; 5; 6]);
expected = [25.2981, 34.7105, 42.5770, -29.8981, 59.0146, 106.4894];
verifyEqual(testCase, Q(1,:), expected, 'AbsTol', 5e-5);
verifyEqual(testCase, sign(Q(:,3)), [1; 1; -1; -1; 1; 1; -1; -1]);
verifyEqual(testCase, sign(Q(:,5)), repmat([1; -1], 4, 1));
end

function testAllBranchesRoundTrip(testCase)
% A local random stream makes the sample repeatable without changing rng.
stream = RandStream('mt19937ar', 'Seed', 625);
m = stanford.model();
samples = (2 * rand(stream, 32, 6) - 1) .* m.limits(:,2).';
for k = 1:size(samples, 1)
    T = stanford.forward(samples(k,:), m);
    [Q, valid] = stanford.inverse(T, m);
    verifyTrue(testCase, any(valid));
    checkBranches(testCase, Q, T, m);
end
end

function testPolesAndCollapsedArm(testCase)
m = stanford.model('in');
for theta = [0, 1e-8, 180 - 1e-8, 180]
    R = stanford.fromZYZ([43, theta, -72]);
    verifyEqual(testCase, stanford.fromZYZ(stanford.zyz(R)), R, 'AbsTol', 1e-11);
    T = stanford.forward([23, 56, -10, 43, theta, -72], m);
    checkBranches(testCase, stanford.inverse(T, m), T, m);
end
T = stanford.forward([12, 78, 0, 13, 14, 52], m);
Q = stanford.inverse(T, m);
verifyEqual(testCase, Q(:,2:3), zeros(8, 2));
checkBranches(testCase, Q, T, m);
end

function testZeroExtensionRecoversLegalWrist(testCase)
% A folded arm has a free shoulder angle. For these reachable poses, the
% neutral representative would need more than 100 degrees of wrist bend.
poses = [0, 125, 0, 0, 55, 0; 12, 78, 0, 13, 24, 52; ...
         -120, -110, 0, -25, -41, -216; 160, 116, 0, 0, 0, 180];
for unit = ["cm","in"]
    m = stanford.model(unit);
    verifyTrue(testCase, all(stanford.withinLimits(poses,m)));
    for k = 1:size(poses,1)
        T = stanford.forward(poses(k,:),m);
        [Q,valid] = stanford.inverse(T,m);
        verifyEqual(testCase, Q(1:4,2), zeros(4,1));
        verifyEqual(testCase, Q(:,3), zeros(8,1));
        verifyFalse(testCase, any(valid(1:4)));
        verifyTrue(testCase, any(valid(5:8)));
        verifyEqual(testCase, valid, stanford.withinLimits(Q,m));
        checkBranches(testCase,Q,T,m);
    end
end
end

function testMixedCollapsedPages(testCase)
m = stanford.model();
poses = [13, 0, 0, 0, 100, -34; 0, 125, 0, 0, 55, 0; ...
         12, 78, 10, 13, 24, 52; -170, -120, 0, 0, -40, 0];
T = zeros(4,4,size(poses,1));
for k = 1:size(poses,1)
    T(:,:,k) = stanford.forward(poses(k,:),m);
end
[Q,valid] = stanford.inverse(T,m);
verifyEqual(testCase, any(valid,1), [true true true false]);
verifyEqual(testCase, Q(:,2,1), zeros(8,1));  % Neutral at the inclusive wrist bound.
for k = 1:size(poses,1)
    [one,ok] = stanford.inverse(T(:,:,k),m);
    verifyEqual(testCase, Q(:,:,k), one, 'AbsTol', 1e-10);
    verifyEqual(testCase, valid(:,k), ok);
    checkBranches(testCase,Q(:,:,k),T(:,:,k),m);
end
end

function testBoundsAndExcess(testCase)
m = stanford.model('in');
Q = [m.limits.'; 0, 0, 30 + 5e-10, 0, 0, 0; -161, 126, -33, 0, 0, 265];
[valid, excess] = stanford.withinLimits(Q, m);
verifyEqual(testCase, valid, [true; true; true; false]);
verifyEqual(testCase, excess, [zeros(3, 6); 1, 1, 3, 0, 0, 5]);
T = stanford.forward([0, 90, 31, 0, 0, 0], m);
[~, within] = stanford.inverse(T, m);
verifyFalse(testCase, any(within));
end

function testInvalidTargets(testCase)
verifyError(testCase, @() stanford.inverse(eye(4)), 'stanford:Unreachable');
T = eye(4);
T(1,4) = 20;
T(4,4) = 0;
verifyError(testCase, @() stanford.inverse(T), 'stanford:Transform');
T(4,4) = 1;
T(1,1) = -1;
verifyError(testCase, @() stanford.inverse(T), 'stanford:Rotation');
verifyError(testCase, @() stanford.zyz(diag([2, 1, 0.5])), 'stanford:Rotation');
end

function testProjectOneEntryPoints(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
folder = fullfile(root, 'Robotics_Project1_314605012');
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder));
originalPath = path;
[T, pose] = robotics_project1_2_314605012([0, 0, 12, 0, 0, -90]);
verifyEqual(testCase, pose, [0, 6.375, 12, 0, 0, -90], 'AbsTol', 1e-12);
[Q, valid] = robotics_project1_1_314605012(T);
verifyTrue(testCase, any(valid));
checkBranches(testCase, Q, T, stanford.model('in'));
verifyError(testCase, @() robotics_project1_2_314605012([0, 0, 31, 0, 0, 0]), ...
    'stanford:JointLimits');
verifyEqual(testCase, path, originalPath);
end

function checkBranches(testCase, Q, T, m)
verifySize(testCase, Q, [8, 6]);
residual = zeros(8, 1);
for j = 1:8
    residual(j) = norm(stanford.forward(Q(j,:), m) - T, 'fro');
end
verifyLessThan(testCase, max(residual), 1e-9);
end
