function [figs, scene] = plotMotion(run, mode, includeProfiles)
%PLOTMOTION Inspect a Stanford arm trajectory in space and over time.
%   figs = stanford.plotMotion(run, 'joint') returns the path and profile
%   figures. Use 'cartesian' to see XYZ derivatives and the IK joint traces.
%   Pass false as the third argument to show the workspace alone.
arguments
    run (1,1) struct
    mode (1,1) string {mustBeMember(mode, ["joint", "cartesian"])} = "joint"
    includeProfiles (1,1) logical = true
end

if mode == "joint"
    name = 'Joint space';
    accent = '#2164D9';
else
    name = 'Cartesian space';
    accent = '#C26718';
end
motion = run.(mode);
figs = makeFigure([name '  /  Tool path'], 1080, 720);
layout = tiledlayout(figs, 3, 3, 'Padding', 'loose', 'TileSpacing', 'compact');
scene.name = name;

% Draw the unblended reference separately. B is a via point, so the
% interpolated trajectory is not required to pass through its centre.
scene.accent = accent;
scene.ax = nexttile(layout, 1, [3 2]);
ax = scene.ax;
styleAxes(ax);
points = reshape(run.targets(1:3, 4, :), 3, []).';
xyz = motion.xyz;
reference = plot3(ax, points(:,1), points(:,2), points(:,3), '--o', ...
    'Color', '#8998AA', 'LineWidth', 1.4, 'MarkerSize', 8, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', '#152C46');
scene.path = plot3(ax, xyz(:,1), xyz(:,2), xyz(:,3), ...
    'Color', accent, 'LineWidth', 2.8);
names = {'A', 'B', 'C'};
for k = 1:3
    text(ax, points(k,1), points(k,2), points(k,3), ['  ' names{k}], ...
        'VerticalAlignment', 'bottom', 'FontSize', 12, ...
        'FontWeight', 'bold', 'Color', '#152C46');
end
axis(ax, 'equal');
axis(ax, 'padded');
view(ax, 25, 20);
xlabel(ax, 'X (cm)');
ylabel(ax, 'Y (cm)');
zlabel(ax, 'Z (cm)');
scene.heading = title(layout, sprintf('%s   /   %d samples   /   %.3f s', ...
    name, numel(run.t), run.t(end)-run.t(1)), 'Color', '#152C46', 'FontSize', 15);
scene.status = subtitle(layout, sprintf('%d samples outside joint limits', ...
    nnz(~motion.inLimits)), 'Color', '#4F6279', 'FontSize', 11);
key = legend(ax, [reference, scene.path], {'A to B to C', 'Tool path'}, ...
    'Orientation', 'horizontal', 'TextColor', '#4F6279', 'Box', 'off', ...
    'AutoUpdate', 'off');
key.Layout.Tile = 'south';

letters = 'XYZ';
scene.traces = gobjects(3, 1);
for k = 1:3
    trace = nexttile(layout, k * 3);
    plotTrace(trace, run.t, xyz(:,k), accent, [letters(k) ' (cm)'], k == 3);
    scene.traces(k) = trace;
end

if includeProfiles
    figs(2) = profileFigure(run, mode, name, accent);
end
end

function fig = profileFigure(run, mode, name, accent)
motion = run.(mode);
jointNames = {'q_1', 'q_2', 'd_3', 'q_4', 'q_5', 'q_6'};
jointUnits = {'deg', 'deg', 'cm', 'deg', 'deg', 'deg'};
if mode == "joint"
    position = motion.q;
    labels = jointNames;
    units = jointUnits;
    nRows = 6;
else
    position = motion.xyz;
    labels = {'X', 'Y', 'Z'};
    units = {'cm', 'cm', 'cm'};
    nRows = 5;
end
fig = makeFigure([name '  /  Profiles'], 1120, 130*nRows + 60);
layout = tiledlayout(fig, nRows, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, [name '   /   Motion profiles'], 'Color', '#152C46', 'FontSize', 15);
series = {position, motion.velocity, motion.acceleration};
headers = {'Position', 'Velocity', 'Acceleration'};
suffix = {'', '/s', '/s^2'};
for k = 1:size(position, 2)
    for column = 1:3
        ax = nexttile(layout);
        label = sprintf('%s (%s%s)', labels{k}, units{k}, suffix{column});
        plotTrace(ax, run.t, series{column}(:,k), accent, label, k == nRows);
        if k == 1
            title(ax, headers{column}, 'Color', '#152C46');
        end
        if mode == "joint" && column == 1
            markLimits(ax, run, motion.q(:,k), k);
        end
    end
end
if mode == "cartesian"
    for k = 1:6
        ax = nexttile(layout);
        label = sprintf('%s (%s)', jointNames{k}, jointUnits{k});
        plotTrace(ax, run.t, motion.q(:,k), accent, label, k > 3);
        title(ax, sprintf('IK  /  Joint %d', k), 'Color', '#152C46', 'FontSize', 10);
        markLimits(ax, run, motion.q(:,k), k);
    end
end
end

function markLimits(ax, run, values, joint)
limits = run.model.limits(joint,:);
crossed = [min(values) < limits(1) - 1e-9, max(values) > limits(2) + 1e-9];
for bound = limits(crossed)
    yline(ax, bound, '--', 'Limit', 'Color', '#AD3043', 'FontSize', 9);
end
end

function plotTrace(ax, t, values, accent, label, bottom)
styleAxes(ax);
plot(ax, t, values, 'LineWidth', 1.8, 'Color', accent);
xlim(ax, [t(1) t(end)]);
ylabel(ax, label);
if bottom
    xlabel(ax, 'Time (s)');
else
    ax.XTickLabel = [];
end
end

function styleAxes(ax)
hold(ax, 'on');
grid(ax, 'on');
set(ax, 'Color', 'w', 'Box', 'off', 'FontSize', 10, 'TickDir', 'out', ...
    'XColor', '#4F6279', 'YColor', '#4F6279', 'ZColor', '#4F6279', ...
    'GridColor', '#849AB5', 'GridAlpha', 0.23);
end

function fig = makeFigure(name, width, height)
fig = figure('Name', name, 'NumberTitle', 'off', 'Color', 'w', ...
    'Units', 'pixels', 'Position', [60 60 width height]);
end
