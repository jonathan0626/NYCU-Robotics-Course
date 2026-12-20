function fig = Project2_Step4_Animation(mode, playbackSpeed)
%PROJECT2_STEP4_ANIMATION Animate either planned trajectory.
if nargin < 1
    mode = 'joint';
end
if nargin < 2
    playbackSpeed = 1;
end
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));
fig = stanford.animate(stanford.plan(), mode, playbackSpeed);
end
