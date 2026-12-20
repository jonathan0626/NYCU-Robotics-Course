function route = waypoints()
%WAYPOINTS Solve the three course poses in centimetres and select joint knots.
%   All feasible branch triples compete on normalized squared joint travel.
%   Joint 6 can have two legal representations of the same orientation.
m = stanford.model('cm');
T = zeros(4,4,3);
T(:,:,1) = [0 0 1 15;  1 0 0 25; 0 1 0  35; 0 0 0 1];
T(:,:,2) = [0 1 0 10; -1 0 0 15; 0 0 1  20; 0 0 0 1];
T(:,:,3) = [0 -1 0 -10; 1 0 0 30; 0 0 1 -15; 0 0 0 1];
route.model = m;
route.targets = T;
route.solutions = zeros(8,6,3);
route.valid = false(8,3);
choices = cell(3,1);

for i = 1:3
    [Q, valid, labels] = stanford.inverse(T(:,:,i), m);
    route.solutions(:,:,i) = Q;
    route.valid(:,i) = valid;
    candidates = [Q, (1:8).'];
    expanded = repmat(candidates, 3, 1);
    expanded(:,6) = expanded(:,6) + repelem([0; -360; 360], 8);
    choices{i} = expanded(stanford.withinLimits(expanded(:,1:6), m),:);
    if isempty(choices{i})
        error('stanford:NoSolution','No in-limit configuration at target %d.',i);
    end
end
route.labels = labels;

% With the middle knot fixed, the two edge costs are independent.
span = diff(m.limits,1,2).';
best = inf;
for k = 1:size(choices{2},1)
    middle = choices{2}(k,:);
    [left, a] = min(sum(((choices{1}(:,1:6) - middle(1:6)) ./ span).^2, 2));
    [right, c] = min(sum(((choices{3}(:,1:6) - middle(1:6)) ./ span).^2, 2));
    if left + right < best
        best = left + right;
        selected = [choices{1}(a,:); middle; choices{3}(c,:)];
    end
end
route.q = selected(:,1:6);
route.branches = selected(:,7);
route.cost = best;
end
