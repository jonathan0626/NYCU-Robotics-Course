function route = Project2_Step1_Calc()
%PROJECT2_STEP1_CALC Solve all targets and print the joint-space selection.
originalPath = path;
restorePath = onCleanup(@() path(originalPath));
addpath(fileparts(fileparts(mfilename('fullpath'))));
route = stanford.waypoints();
stanford.printWaypoints(route);
end
