function [T, pose] = robotics_project1_2_314605012(q)
%ROBOTICS_PROJECT1_2_314605012 Forward kinematics in degrees and inches.
%   [T, pose] = robotics_project1_2_314605012([q1 q2 d3 q4 q5 q6])
%   pose contains [x y z phi theta psi] with ZYZ Euler angles.
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));
m = stanford.model('in');

if nargin == 0
    names = {'q1 (deg)', 'q2 (deg)', 'd3 (in)', 'q4 (deg)', 'q5 (deg)', 'q6 (deg)'};
    q = zeros(1, 6);
    for k = 1:6
        prompt = sprintf('%s [%g, %g] = ', names{k}, m.limits(k,:));
        while true
            value = str2double(input(prompt, 's'));
            if isreal(value) && value >= m.limits(k,1) && value <= m.limits(k,2)
                q(k) = value;
                break
            end
            disp('Enter a number within the displayed interval.');
        end
    end
end

validateattributes(q, {'numeric'}, {'real', 'finite', 'vector', 'numel', 6});
q = double(q(:));
if ~stanford.withinLimits(q.', m)
    error('stanford:JointLimits', 'One or more joints exceed the course limits.');
end
T = stanford.forward(q, m);
pose = [T(1:3,4).', stanford.zyz(T(1:3,1:3))];

if nargout == 0
    disp('Tool transform T');
    disp(T);
    fprintf('Position (in)   [% .6f % .6f % .6f]\n', pose(1:3));
    fprintf('ZYZ (deg)       [% .6f % .6f % .6f]\n', pose(4:6));
end
end
