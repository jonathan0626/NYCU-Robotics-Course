function [motion, t] = Project2_Step3_Cartesian(showPlots)
%PROJECT2_STEP3_CARTESIAN Inspect cartesian-space motion. Pass false to skip plots.
if nargin == 0
    showPlots = true;
end
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));
result = stanford.plan();
motion = result.cartesian;
t = result.t;
if any(~motion.inLimits)
    fprintf('Cartesian branch %d exceeds joint limits at %d of %d samples.\n', ...
        motion.branch, nnz(~motion.inLimits), numel(t));
end
if showPlots
    stanford.plotMotion(result, 'cartesian');
end
end
