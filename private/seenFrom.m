function q = seenFrom(pose, pts)
% SEENFROM  The way back from PLACE: points or poses in the map, as seen from this pose.
q = place([0 0 -pose(3)], [pts(:,1:2) - pose(1:2), pts(:,3:end)]);
end
