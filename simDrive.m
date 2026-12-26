function d = simDrive(b, seed, stops)
% SIMDRIVE  Send a simulated robot round a building, past every room it can get into, or past the given stops.
%   d.Truth(k,:)     where the robot really was, [x y heading]
%   d.Scans{k}       what its lidar saw, points in the robot's frame
%   d.Odometry(k,:)  what its wheels claim happened since step k-1
%   d.Wheels(k,:)    where it would think it is if it trusted only its wheels
if nargin < 3, stops = b.Rooms(:,1:2) + b.Rooms(:,3:4)/2; end
rng(seed, 'twister');
d.Truth = plan(b.Walls, stops);
n = size(d.Truth, 1);
d.Scans = cell(n, 1);
d.Odometry = zeros(n, 3);
d.Wheels = d.Truth;
for k = 1:n
    d.Scans{k} = lidar(b.Walls, d.Truth(k,:));
    if k == 1, continue, end
    move = seenFrom(d.Truth(k-1,:), d.Truth(k,:));
    noise = [.015 .01 hypot(deg2rad(.6), .02*move(3))].*randn(1,3);  % cheap wheels: 2% of every turn, and drift
    d.Odometry(k,:) = move + noise;
    d.Wheels(k,:) = place(d.Wheels(k-1,:), d.Odometry(k,:));
end
end

function pts = lidar(walls, pose)
% One sweep: 180 beams, 12 m range, 2 cm noise.
a = (-180:2:178)'*pi/180;
u = [cos(a + pose(3)) sin(a + pose(3))];
e = walls(:,3:4) - walls(:,1:2);
w = walls(:,1:2) - pose(1:2);
den = u(:,1).*e(:,2)' - u(:,2).*e(:,1)';
far = (w(:,1).*e(:,2) - w(:,2).*e(:,1))'./den;        % distance along the beam
on = (u(:,2).*w(:,1)' - u(:,1).*w(:,2)')./den;        % position along the wall, 0 to 1
far(~(far > 0 & on >= 0 & on <= 1)) = inf;
r = min(far, [], 2) + .02*randn(numel(a), 1);
ok = r < 12;
pts = r(ok).*[cos(a(ok)) sin(a(ok))];
end

function path = plan(walls, stops)
% A safe route past every stop, always on to the nearest one left, sampled every 0.25 m.
step = .25;
n = round(max(walls(:))/step) + 1;
[X, Y] = ndgrid((0:n-1)*step);
xy = [X(:) Y(:)];
gap = inf(n^2, 1);
for w = walls'                                        % clearance of every grid point
    e = w(3:4) - w(1:2);
    t = min(max((xy - w(1:2)')*e/(e'*e), 0), 1);
    gap = min(gap, vecnorm(xy - w(1:2)' - t*e', 2, 2));
end
id = reshape(1:n^2, n, n);
E = [reshape(id(1:n-1,:),[],1), reshape(id(2:n,:),[],1)
     reshape(id(:,1:n-1),[],1), reshape(id(:,2:n),[],1)
     reshape(id(1:n-1,1:n-1),[],1), reshape(id(2:n,2:n),[],1)
     reshape(id(2:n,1:n-1),[],1), reshape(id(1:n-1,2:n),[],1)];
E = E(all(gap(E) > .4, 2),:);
G = graph(E(:,1), E(:,2), vecnorm(xy(E(:,1),:) - xy(E(:,2),:), 2, 2).*(1 + .3./gap(E(:,2))), n^2);
part = conncomp(G)';
reach = find(part == mode(part(gap > .4)));           % furniture can seal off a corner
at = zeros(size(stops,1), 1);
for k = 1:numel(at)
    [~, j] = min(vecnorm(xy(reach,:) - stops(k,:), 2, 2));
    at(k) = reach(j);
end
route = at(1);
left = at(2:end);
while ~isempty(left)
    [~, j] = min(vecnorm(xy(left,:) - xy(route(end),:), 2, 2));
    leg = shortestpath(G, route(end), left(j))';
    route = [route; leg(2:end)]; %#ok<AGROW>
    left(j) = [];
end
p = movmean(xy(route,:), 5, 1);
s = [0; cumsum(vecnorm(diff(p), 2, 2))];
[s, k] = unique(s);
p = interp1(s, p(k,:), (0:step:s(end))');
v = [diff(p); p(end,:) - p(end-1,:)];
path = [p, unwrap(atan2(v(:,2), v(:,1)))];
end
