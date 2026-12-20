function [motion, t] = Project2_Step2_Joint(showPlots)
%PROJECT2_STEP2_JOINT Inspect joint-space motion. Pass false to skip plots.
if nargin == 0
    showPlots = true;
end
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));
result = stanford.plan();
motion = result.joint;
t = result.t;
if showPlots
    stanford.plotMotion(result, 'joint');
end
end
