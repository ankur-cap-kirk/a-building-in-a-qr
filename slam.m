function [map, path] = slam(scans, odometry, watch)
% SLAM  Drive through a building once, drawing the map and working out the path together.
%   scans{k} is one lidar sweep (N-by-2 points in the robot's frame) and
%   odometry(k,:) is what the wheels claim happened since sweep k-1.
%   map is a GridMap and path(k,:) is where sweep k was made, [x y heading].
%   watch(k, map, path) is called after every sweep, if given, so that somebody can draw it.
%   The map starts where the robot does, turned so that the walls run along the rows of cells:
%   straight walls take far less room in the QR code than slanted ones.
arguments
    scans cell
    odometry (:,3) double
    watch = []
end
map = GridMap;                               % the map everybody sees
blobs = BlobMap;                             % what the robot lines its sweeps up with
path = zeros(numel(scans), 3);
[way, half] = shape(add(blobs, scans{1}));   % the stretches of wall in the first sweep
path(1,3) = -angle(sum(half.^3.*(way*[1; 1i]).^4))/4;     % to the 4th power, all four walls of a room point the same way
for k = 1:numel(scans)
    if k > 1
        path(k,:) = blobs.align(scans{k}, place(path(k-1,:), odometry(k,:)));
    end
    blobs = blobs.add(place(path(k,:), scans{k}));
    map = map.add(path(k,:), scans{k});
    if ~isempty(watch), watch(k, map, path(1:k,:)), end
end
end
