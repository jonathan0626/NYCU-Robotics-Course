function [Q, valid, labels] = robotics_project1_1_314605012(T)
%ROBOTICS_PROJECT1_1_314605012 Inverse kinematics in degrees and inches.
%   Run without arguments for the original interactive exercise.
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));

if nargin == 0
    disp('Enter a 4-by-4 transform with the translation in inches.');
    disp('Example: [1 0 0 0; 0 1 0 6.375; 0 0 1 12; 0 0 0 1]');
    T = input('T = ');
end
[Q, valid, labels] = stanford.inverse(T, stanford.model('in'));

if nargout == 0
    branches = array2table(Q, 'VariableNames', ...
        {'q1_deg', 'q2_deg', 'd3_in', 'q4_deg', 'q5_deg', 'q6_deg'}, ...
        'RowNames', cellstr(labels));
    branches.inLimits = valid;
    disp(branches);
end
end
