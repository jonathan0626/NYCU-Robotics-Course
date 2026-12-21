function tests = testArtifacts
%TESTARTIFACTS Verify the exported data and original entry points.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
    fullfile(root, 'Robotics_Project2_314605012')));
testCase.TestData.root = root;
testCase.TestData.result = stanford.plan();
end

function testLegacyProject2(testCase)
result = testCase.TestData.result;
originalPath = path;
route = Project2_Step1_Calc();
[joint, tj] = Project2_Step2_Joint(false);
[cart, tc] = Project2_Step3_Cartesian(false);
verifyEqual(testCase, route.q, result.q);
verifyEqual(testCase, joint.q, result.joint.q);
verifyEqual(testCase, cart.q, result.cartesian.q);
verifyEqual(testCase, [tj tc], [result.t result.t]);
verifyEqual(testCase, path, originalPath);
end

function testReplayMatchesPlanner(testCase)
folder = tempname;
mkdir(folder);
cleanup = onCleanup(@() rmdir(folder,'s'));
file = fullfile(folder,'samples.js');
export_viewer(file);
saved = readSamples(fullfile(testCase.TestData.root,'viewer','samples.js'));
current = readSamples(file);
result = testCase.TestData.result;
verifyEqual(testCase, saved.time(:), result.t, 'AbsTol', 1e-10);
verifyEqual(testCase, saved.targets, squeeze(result.targets(1:3,4,:)).');
verifyEqual(testCase, saved.limits, result.model.limits);
events = stanford.audit(result);
verifyEqual(testCase,[saved.events.time],[events.time],'AbsTol',1e-10);
verifyEqual(testCase,[saved.events.rank],[events.rank]);
for i = 1:numel(events)
    verifyEqual(testCase,saved.events(i).q(:),events(i).q(:),'AbsTol',1e-9);
    verifyEqual(testCase,saved.events(i).axes(:),events(i).axes(:),'AbsTol',1e-9);
    for source = {saved,current}
        other = source{1}.events(i).other;
        verifyEqual(testCase,other.mode,events(i).other.mode);
        verifyEqual(testCase,other.time,events(i).time,'AbsTol',1e-10);
        verifyEqual(testCase,other.rank,events(i).other.rank);
        for key = ["q","xyz","shoulder","axes"]
            verifyEqual(testCase,other.(key)(:),events(i).other.(key)(:),'AbsTol',1e-9);
        end
    end
end
for mode = ["joint", "cartesian"]
    track = saved.(mode);
    actual = result.(mode);
    verifyEqual(testCase, track.valid(:), actual.inLimits);
    verifyEqual(testCase, track.length, actual.distance, 'AbsTol', 1e-6);
    for key = ["q","xyz","shoulder"]
        verifyEqual(testCase, track.(key), actual.(key), 'AbsTol', 1e-6);
    end
    verifyEqual(testCase, track.axes, reshape(actual.rotation,9,[]).', 'AbsTol', 1e-6);
    verifyEqual(testCase, current.(mode).valid, track.valid);
    verifyEqual(testCase, current.(mode).xyz, track.xyz, 'AbsTol', 1.1e-6);
end
end

function data = readSamples(file)
raw = fileread(file);
data = jsondecode(extractBefore(extractAfter(raw,'globalThis.motionData = '),';'));
end
