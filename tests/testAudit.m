function tests = testAudit
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(mfilename('fullpath')));
testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
testCase.TestData.result = stanford.plan();
end

function testBatchMatchesScalar(testCase)
s = testCase.TestData.result;
T = s.targets;
% Include a wrist pole and a collapsed slide among ordinary pages.
T(:,:,4) = stanford.forward([35 28 26 80 0 -35],s.model);
T(:,:,5) = stanford.forward([0 0 0 0 0 0],s.model);
[Q,valid,labels] = stanford.inverse(T,s.model);
verifySize(testCase,Q,[8 6 5]);
verifySize(testCase,valid,[8 5]);
R = T(1:3,1:3,:);
verifyEqual(testCase,stanford.fromZYZ(stanford.zyz(R)),R,'AbsTol',1e-10);
for i = 1:size(T,3)
    [qi,ok,names] = stanford.inverse(T(:,:,i),s.model);
    verifyEqual(testCase,Q(:,:,i),qi,'AbsTol',1e-10);
    verifyEqual(testCase,valid(:,i),ok);
    verifyEqual(testCase,labels,names);
    for k = 1:8
        verifyEqual(testCase,stanford.forward(Q(k,:,i),s.model),T(:,:,i),'AbsTol',1e-9);
    end
end
end

function testBadPages(testCase)
T = testCase.TestData.result.targets;
T(1,1,2) = 1;
verifyError(testCase,@() stanford.inverse(T),'stanford:Rotation');
T(:,:,2) = eye(4);
verifyError(testCase,@() stanford.inverse(T),'stanford:Unreachable');
T(4,4,2) = 0;
verifyError(testCase,@() stanford.inverse(T),'stanford:Transform');
end

function testBetweenSamples(testCase)
s = testCase.TestData.result;
events = stanford.audit(s);
verifyEqual(testCase,{events.kind},{'wrist','extension','limit'});
verifyEqual(testCase,[events.rank],[5 5 6]);
% Both singularities occur on constant-velocity portions. Solve each line
% independently and check that neither adjacent 2 ms sample loses rank.
q = s.q;
expected = [0.1+0.4*q(1,5)/(q(1,5)-q(2,5)), 0.5+0.4*q(2,3)/(q(2,3)-q(3,3))];
verifyEqual(testCase,[events(1:2).time],expected,'AbsTol',1e-11);
joint = stanford.blend(q,[0 expected 1],s.width);
for k = 1:2
    verifyEqual(testCase,events(k).q,joint(k+1,:),'AbsTol',1e-9);
    next = find(s.t > events(k).time,1);
    for idx = [next-1 next]
        [~,~,J] = stanford.forward(s.joint.q(idx,:),s.model);
        verifyEqual(testCase,rank(J),6);
    end
end
verifyEqual(testCase,events(3).q(5),100,'AbsTol',1e-9);
verifyGreaterThan(testCase,events(3).time,0.766);
verifyLessThan(testCase,events(3).time,0.768);
coarse = stanford.audit(stanford.plan(1/113));
verifyEqual(testCase,[events.time],[coarse.time],'AbsTol',1e-10);
end

function testOtherPlanAtExactEventTimes(testCase)
% Check an independent sample grid to catch nearest-frame substitutions.
for s = {testCase.TestData.result, stanford.plan(1/113)}
    run = s{1};
    events = stanford.audit(run);
    t = [0 events.time run.t(end)];
    joint = stanford.blend(run.q,t,run.width);
    cart = stanford.blend(run.cartesian.knots,t,run.width);
    for i = 1:numel(events)
        event = events(i);
        other = event.other;
        verifyEqual(testCase,other.time,event.time);
        if strcmp(event.mode,'joint')
            verifyEqual(testCase,other.mode,'cartesian');
            pose = cart(i+1,:);
            goal = [stanford.fromZYZ(pose(4:6)),pose(1:3).'; 0 0 0 1];
            branches = stanford.inverse(goal,run.model);
            expected = branches(run.cartesian.branch,:);
        else
            verifyEqual(testCase,other.mode,'joint');
            expected = joint(i+1,:);
        end
        [T,origins,J] = stanford.forward(expected,run.model);
        verifyEqual(testCase,other.q,expected,'AbsTol',1e-9);
        verifyEqual(testCase,other.xyz,T(1:3,4).','AbsTol',1e-9);
        verifyEqual(testCase,other.axes,reshape(T(1:3,1:3),1,9),'AbsTol',1e-9);
        verifyEqual(testCase,other.shoulder,origins(:,3).','AbsTol',1e-9);
        verifyEqual(testCase,other.rank,rank(J));
    end
end
end
