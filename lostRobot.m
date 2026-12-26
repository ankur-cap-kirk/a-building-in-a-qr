function [pose, sure, places, own, path] = lostRobot(map, scans, odometry)
% LOSTROBOT  Best guess of where a lost robot is now, from the sweeps it has made so far.
%   It draws its own little map with the same SLAM as the first robot, then
%   looks for the one place in the big map where what it has seen fits.
%   own and path are that little map and its way through it.
[own, path] = slam(scans, odometry);
pts = cellfun(@place, num2cell(path, 2), scans(:), 'UniformOutput', false);
[pose, sure, places] = findSelf(map, seenFrom(path(end,:), vertcat(pts{:})));     % as seen from where it stands now
end
