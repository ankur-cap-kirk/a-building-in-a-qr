function [pose, sure, places, own, path] = lostRobot(map, scans, odometry)
% LOSTROBOT  Best guess of where a lost robot is now, from the sweeps it has made so far.
%   It draws its own little map with the same SLAM as the first robot, then
%   looks for the one place in the big map where what it has seen fits.
%   own and path are that little map and its way through it.
[own, path] = slam(scans, odometry);
pts = cellfun(@place, num2cell(path, 2), scans(:), 'UniformOutput', false);
[pose, sure, places] = findSelf(map, seenFrom(path(end,:), vertcat(pts{:})));     % as seen from where it stands now
end

function [pose, sure, places] = findSelf(map, pts)
% FINDSELF  Where in the map was this patch of lidar points seen? No first guess needed.
%   map     a GridMap
%   pts     what the lost robot has seen so far, N-by-2 in its own frame
%   sure    true if the patch fits well here, and clearly better than anywhere else
%   places  the different places it might be, best first: [x y heading fit], fit from 0 to 1
pose = [0 0 0];  sure = false;  places = zeros(0, 4);
if isempty(pts) || ~any(map.Odds > 0, 'all'), return, end      % it has seen nothing yet, or the map shows no walls

% How far is every cell from the nearest wall? The search was made for cells of 10 cm.
k = max(round(map.Cell/.1), 1);
map.Cell = map.Cell/k;
map.Odds = kron(map.Odds, ones(k));
m = ceil(1/map.Cell);                                 % a margin of 1 m around the map
D = double(bwdist(padarray(map.Odds, [m m]) > 0))*map.Cell;
x = map.Corner(1) + ((1:size(D,1)) - m - .5)*map.Cell;
y = map.Corner(2) + ((1:size(D,2)) - m - .5)*map.Cell;
gap = griddedInterpolant({x, y}, D, 'linear', 'nearest');

% Try every second cell at every 3 degrees. The sum of F over the shifted points
% is a correlation, which the FFT gives for all positions at once.
F = single(exp(-(D(1:2:end,1:2:end)/.2).^2/2));       % 1 at a wall, 0 well away from one
step = 2*map.Cell;
n = 32*ceil((size(F) + max(vecnorm(pts, 2, 2))/step + 2)/32);
G = fft2(F, n(1), n(2));
found = zeros(0, 4);
for h = deg2rad(0:3:357)
    k = round(place([0 0 h], pts)/step);
    R = accumarray(mod(k, n) + 1, single(1), n);
    S = real(ifft2(G.*conj(fft2(R))));
    [v, i] = maxk(reshape(S(1:size(F,1), 1:size(F,2)), [], 1), 3);
    [r, c] = ind2sub(size(F), i);
    found = [found; [x(1) y(1)] + ([r c] - 1)*step, repmat(h, 3, 1), double(v)]; %#ok<AGROW>
end

% Polish the 30 best different places and keep the one that fits best.
found = sortrows(found, -4);
some = pts(round(linspace(1, size(pts,1), min(300, size(pts,1)))),:);
best = zeros(0, 4);
while ~isempty(found) && size(best,1) < 30
    p = polish(gap, some, found(1,1:3), map.Cell);
    best(end+1,:) = [p, mean(exp(-(gap(place(p, some))/.1).^2/2))]; %#ok<AGROW>
    found = found(different(found, found(1,:), .5, 10),:);
end
best = sortrows(best, -4);
while ~isempty(best)                                  % some have slid into the same place
    places(end+1,:) = best(1,:); %#ok<AGROW>
    best = best(different(best, best(1,:), 1, 20),:);
end
pose = polish(gap, pts, places(1,1:3), map.Cell);
sure = places(1,4) > .75 && places(1,4) - max([0; places(2:end,4)]) > .1;
end

function pose = polish(gap, pts, guess, cell)
% Slide the points onto the walls: Gauss-Newton on their distance from the nearest one.
pose = guess;
weak = diag([.03 .03 deg2rad(1)].^-2)/1e3;            % stops it sliding along a bare corridor
for k = 1:25
    q = place(pose, pts);
    e = gap(q);
    use = e < max(.6*.85^k, 1.2*cell);                % forgiving at first, strict at the end
    n = [gap(q + [cell/2 0]) - gap(q - [cell/2 0]), gap(q + [0 cell/2]) - gap(q - [0 cell/2])]/cell;
    r = q - pose(1:2);
    J = [n, n(:,2).*r(:,1) - n(:,1).*r(:,2)]/(cell/3);
    J = J(use,:);
    move = -(J'*J + weak) \ (J'*e(use)/(cell/3) + weak*(pose - guess)');
    pose = pose + move';
    if max(abs(move)) < 1e-4 && k > 10, break, end
end
end

function yes = different(list, p, metres, degrees)
yes = vecnorm(list(:,1:2) - p(1:2), 2, 2) > metres | abs(sin((list(:,3) - p(3))/2)) > sind(degrees/2);
end
