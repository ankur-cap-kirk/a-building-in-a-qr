function q = place(pose, pts)
% PLACE  Points [x y] or poses [x y heading] as seen from this pose, moved into its map.
c = cos(pose(3));  s = sin(pose(3));
q = [pts(:,1:2)*[c s; -s c] + pose(1:2), pts(:,3:end) + pose(3)];
end
