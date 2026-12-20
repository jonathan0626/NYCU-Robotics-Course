function tests = testJacobian
%TESTJACOBIAN Check base-frame rates and independent loss of mobility.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
end

function testCentralDifferences(testCase)
% Perturb by h radians for a revolute joint and h length units for the slide.
h = 1e-5;
steps = diag([rad2deg(h), rad2deg(h), h, rad2deg(h), rad2deg(h), rad2deg(h)]);
for unit = ["cm", "in"]
    m = stanford.model(unit);
    for extension = [17, -12]
        q = [32, -47, extension, 64, 25, -96];
        [T, ~, J] = stanford.forward(q, m);
        numeric = zeros(6, 6);
        for k = 1:6
            Tplus = stanford.forward(q + steps(k,:), m);
            Tminus = stanford.forward(q - steps(k,:), m);
            derivative = (Tplus - Tminus) / (2*h);
            % Rdot * R' is the base-frame angular velocity skew matrix.
            W = derivative(1:3,1:3) * T(1:3,1:3).';
            numeric(:,k) = [derivative(1:3,4); W(3,2); W(1,3); W(2,1)];
        end
        verifyEqual(testCase, J, numeric, 'AbsTol', 1e-8);
    end
end
end

function testPrismaticAndWristColumns(testCase)
[~, ~, J] = stanford.forward([90; 90; 12; 30; 45; 60]);
verifyEqual(testCase, J(:,3), [0; 1; 0; 0; 0; 0], 'AbsTol', 1e-12);
% The course model has no tool offset from the spherical wrist centre.
verifyEqual(testCase, J(1:3,4:6), zeros(3), 'AbsTol', 1e-12);
end

function testSingularities(testCase)
q = [25, 40, 22, 35, -60, 75];
[~, ~, regular] = stanford.forward(q);
verifyEqual(testCase, rank(regular), 6);
collapsed = q;
collapsed(3) = 0;
[~, ~, arm] = stanford.forward(collapsed);
verifyEqual(testCase, rank(arm), 5);
verifyEqual(testCase, rank(arm(1:3,:)), 2);
aligned = q;
aligned(5) = 0;
[~, ~, wrist] = stanford.forward(aligned);
verifyEqual(testCase, rank(wrist), 5);
verifyEqual(testCase, wrist(:,4), wrist(:,6), 'AbsTol', 1e-12);
end
