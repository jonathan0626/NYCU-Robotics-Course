function events = audit(result)
%AUDIT Locate the course joint singularities and first Cartesian wrist limit.
%   Times are solved on the motion curves, not rounded to the replay grid.
%   Each event contains a full pose and the rank of the geometric Jacobian.
%   Its other field stores the other plan's pose at exactly the same time.
m = result.model;
w = result.width;
duration = result.t(end);
edges = [0, w, (duration-w)/2, (duration+w)/2, duration-w, duration];
[q,v,a] = stanford.blend(result.q, edges, w);
events = struct('time',{},'mode',{},'kind',{},'rank',{},'q',{}, ...
                'xyz',{},'shoulder',{},'axes',{});

% det(J) = d3^2 * sin(theta2) * sin(theta5) for this DH model.
% The in-limit joint interpolant has |theta2|, |theta5| < 180 degrees.
% Check each factor separately. The squared slide factor never changes sign.
if any(abs(result.q(:,[2 5])) >= 180,'all')
    error('stanford:AuditRange','The course analysis requires wrist and shoulder bends below 180 degrees.');
end
axesToCheck = [2 3 5];
kinds = {'shoulder','extension','wrist'};
for i = 1:numel(axesToCheck)
    axis = axesToCheck(i);
    for k = 1:numel(edges)-1
        h = edges(k+1)-edges(k);
        poly = [a(k,axis)/2, v(k,axis), q(k,axis)];
        if all(poly == 0)
            error('stanford:SingularInterval','Axis %d vanishes over an entire phase.',axis);
        end
        times = roots(poly);
        for root = times(:).'
            if abs(imag(root)) > 1e-10 || real(root) < -1e-12 || real(root) > h+1e-12
                continue
            end
            dt = min(max(real(root),0),h);
            t = edges(k)+dt;
            if any(strcmp({events.kind},kinds{i}) & abs([events.time]-t) <= 1e-10)
                continue
            end
            state = q(k,:) + dt*v(k,:) + dt^2*a(k,:)/2;
            state(axis) = 0;  % Exact factor at the analytical root.
            events(end+1) = record(t,'joint',kinds{i},state,m); %#ok<AGROW>
        end
    end
end

% The selected Cartesian track crosses the positive fifth-axis bound.
% Use the first violating sample only to bracket the underlying root.
limit = m.limits(5,2);
first = find(result.cartesian.q(:,5) > limit,1);
if ~isempty(first) && first > 1
    interval = result.t([first-1 first]);
    t = fzero(@(x) wristResidual(x,result,limit),interval);
    [~,state] = wristResidual(t,result,limit);
    events(end+1) = record(t,'cartesian','limit',state,m);
end
[~,order] = sort([events.time]);
events = events(order);
for i = 1:numel(events)
    t = events(i).time;
    if strcmp(events(i).mode,'joint')
        other = 'cartesian';
        state = cartesianAt(t,result);
    else
        other = 'joint';
        state = blendAt(t,result.q,result);
    end
    events(i).other = record(t,other,'',state,m);
end
end

function [value,state] = wristResidual(t,result,limit)
state = cartesianAt(t,result);
value = state(5) - limit;
end

function state = cartesianAt(t,result)
pose = blendAt(t,result.cartesian.knots,result);
T = [stanford.fromZYZ(pose(4:6)), pose(1:3).'; 0 0 0 1];
rows = stanford.inverse(T,result.model);
state = rows(result.cartesian.branch,:);
end

function state = blendAt(t,knots,result)
% Preserve the full duration when sampling an intermediate pose.
grid = unique([0 t result.t(end)]);
poses = stanford.blend(knots,grid,result.width);
state = poses(grid == t,:);
end

function e = record(t,mode,kind,q,m)
[T,origins,J] = stanford.forward(q,m);
e.time = t;
e.mode = mode;
e.kind = kind;
e.rank = rank(J);
e.q = q;
e.xyz = T(1:3,4).';
e.shoulder = origins(:,3).';
e.axes = reshape(T(1:3,1:3),1,9);
end
