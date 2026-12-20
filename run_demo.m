function result = run_demo(view)
%RUN_DEMO Compute both motions. Pass 'plots' or 'animate' to create figures.
arguments
    view (1,1) string {mustBeMember(view,["summary","plots","animate"])} = "summary"
end
result = stanford.plan();
result.events = stanford.audit(result);
stanford.printWaypoints(result);
fprintf('%-12s %12s %14s %16s\n','Planner','Length (cm)','Within limits','Closest to B (cm)');
B = result.targets(1:3,4,2).';
for mode = ["joint","cartesian"]
    path = result.(mode);
    fprintf('%-12s %12.3f %9d/%-4d %16.3f\n', mode, path.distance, ...
        nnz(path.inLimits), numel(result.t), min(vecnorm(path.xyz-B,2,2)));
    if ~all(path.inLimits)
        first = find(~path.inLimits,1);
        fprintf('  First out-of-range sample at %.3f s. Peak excess by axis [deg, d3 in cm]\n', ...
            result.t(first));
        fprintf('  %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f\n', max(path.excess,[],1));
    end
    if view == "plots"
        stanford.plotMotion(result,mode);
    end
end
fprintf('\n%-12s %-14s %12s %9s\n','Planner','Event','Time (s)','Rank');
for event = result.events
    fprintf('%-12s %-14s %12.9f %9d\n',event.mode,event.kind,event.time,event.rank);
end
if view == "animate"
    stanford.animate(result,"joint");
end
end
