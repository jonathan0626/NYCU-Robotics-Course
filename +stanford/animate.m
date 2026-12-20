function fig = animate(run, mode, playbackSpeed)
%ANIMATE Replay the sampled joint states, with live tool and joint readouts.
%   stanford.animate(run, 'cartesian', 0.2) plays at one fifth speed.
%   Close the figure to end playback early.
arguments
    run (1,1) struct
    mode (1,1) string {mustBeMember(mode, ["joint", "cartesian"])} = "joint"
    playbackSpeed (1,1) double {mustBeReal, mustBeFinite, mustBePositive} = 0.2
end

[fig, scene] = stanford.plotMotion(run, mode, false);
ax = scene.ax;
motion = run.(mode);
% Fix the view to encompass the swept shoulder, all targets and tool axes.
toolLength = 6;
targets = reshape(run.targets(1:3, 4, :), 3, []).';
extent = [motion.xyz; targets; motion.shoulder; 0 0 0];
low = min(extent, [], 1) - toolLength - 1;
high = max(extent, [], 1) + toolLength + 1;
axis(ax, [low(1) high(1) low(2) high(2) low(3) high(3)]);
axis(ax, 'vis3d');

% Reuse graphics handles. The sampled tool path stays visible behind its
% coloured trace, even if some display frames are skipped on a slow machine.
plot3(ax, motion.xyz(:,1), motion.xyz(:,2), motion.xyz(:,3), ...
    'Color', '#CAD5E3', 'LineWidth', 1.4);
uistack(scene.path, 'top');
arm = plot3(ax, NaN, NaN, NaN, '-o', 'Color', '#152C46', ...
    'LineWidth', 5, 'MarkerSize', 8, 'MarkerFaceColor', 'w');
axesRGB = {'#D04451', '#158567', '#2164D9'};
frame = gobjects(3, 1);
markers = gobjects(3, 1);
for k = 1:3
    frame(k) = plot3(ax, NaN, NaN, NaN, 'Color', axesRGB{k}, 'LineWidth', 2.3);
    markers(k) = plot(scene.traces(k), NaN, NaN, 'o', 'MarkerSize', 8, ...
        'MarkerFaceColor', scene.accent, 'MarkerEdgeColor', 'w');
end

% Elapsed wall time selects the most recent sample. Render both endpoints
% explicitly and yield to the event loop between frames.
t = run.t - run.t(1);
index = 1;
while isgraphics(fig) && isgraphics(ax)
    q = motion.q(index,:);
    % Read the same FK samples as the plots. The wrist frames coincide.
    tip = motion.xyz(index,:).';
    updateLine(arm, [zeros(3,1), motion.shoulder(index,:).', tip]);
    updateLine(scene.path, motion.xyz(1:index,:).');
    for k = 1:3
        updateLine(frame(k), [tip, tip + toolLength * motion.rotation(:,k,index)]);
        set(markers(k), 'XData', run.t(index), 'YData', tip(k));
    end
    scene.heading.String = sprintf('%s   /   %.3f s    /    XYZ  [%.1f, %.1f, %.1f] cm', ...
        scene.name, run.t(index), tip);
    if motion.inLimits(index)
        status = 'Within joint limits';
        scene.status.Color = '#4F6279';
    else
        joints = find(motion.excess(index,:) > 0);
        status = ['Outside limits on joint ' char(strjoin(string(joints), ', '))];
        scene.status.Color = '#AD3043';
    end
    scene.status.String = {status, ...
        sprintf('q1 %.1f°    q2 %.1f°    d3 %.1f cm    q4 %.1f°    q5 %.1f°    q6 %.1f°', q)};
    drawnow;
    if index == numel(t) || ~isgraphics(fig)
        break
    end
    if index == 1
        timerStart = tic;
    end
    last = index;
    while index == last && isgraphics(fig)
        pause(1/60);
        index = find(t <= toc(timerStart) * playbackSpeed, 1, 'last');
    end
end
end

function updateLine(handle, points)
set(handle, 'XData', points(1,:), 'YData', points(2,:), 'ZData', points(3,:));
end
