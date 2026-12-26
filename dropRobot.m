function [after, off] = dropRobot(map, d, home)
% DROPROBOT  Let a lost robot make this drive, looking around every 4 sweeps until it is sure where it is.
%   home   where the frame of d.Truth lies on the map: only to check the answer
%   after  metres it had driven by then, NaN if it was never sure within 60 sweeps (15 m in the simulation)
%   off    how far off it was, Inf if it was in the wrong place
after = nan;  off = nan;
for n = 1:4:min(61, numel(d.Scans))
    [pose, sure] = lostRobot(map, d.Scans(1:n), d.Odometry(1:n,:));
    if ~sure, continue, end
    after = sum(vecnorm(d.Odometry(2:n,1:2), 2, 2));
    truth = place(home, d.Truth(n,:));
    off = norm(pose(1:2) - truth(1:2));
    if off > .5 || abs(sin((pose(3) - truth(3))/2)) > sind(5), off = inf; end
    return
end
end
