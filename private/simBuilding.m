function b = simBuilding(seed, side, furniture)
% SIMBUILDING  A random office floor with rooms, doors and furniture.
%   With a number for furniture, it is the same floor with all its furniture replaced.
%   b.Walls has one straight piece [x1 y1 x2 y2] per row, in metres.
%   b.Rooms has one room [x y width height] per row.
arguments
    seed (1,1) double
    side (1,1) double = 30
    furniture (1,1) double = 0
end
rng(seed, 'twister');                                 % generator named, because parallel workers default to another one
walls = [0 0 side 0; side 0 side side; side side 0 side; 0 side 0 0];
doors = zeros(0,2);
rooms = zeros(0,4);
todo = [0 0 side side];
while ~isempty(todo)                                  % keep halving rooms until they are room-sized
    r = todo(end,:);
    todo(end,:) = [];
    [long, ax] = max(r(3:4));
    along = [0 0];  along(3-ax) = 1;                  % direction of the dividing wall
    len = r(5-ax);
    split = false;
    if long > 5 + 4*rand
        for attempt = 1:20                            % a wall must not end in somebody's doorway
            cut = long*(.3 + .4*rand);
            from = r(1:2);  from(ax) = from(ax) + cut;
            split = all(vecnorm(doors - from, 2, 2) > .9) && all(vecnorm(doors - from - along*len, 2, 2) > .9);
            if split, break, end
        end
    end
    if ~split
        rooms(end+1,:) = r; %#ok<AGROW>
        continue
    end
    at = sort(.9 + rand(1, 1 + (len > 9))*(len - 1.8));
    if numel(at) == 2 && diff(at) < 2, at = at(1); end
    doors = [doors; from + at'.*along]; %#ok<AGROW>
    stops = [0, reshape([at - .55; at + .55], 1, []), len];
    for k = 1:2:numel(stops)
        walls(end+1,:) = [from + stops(k)*along, from + stops(k+1)*along]; %#ok<AGROW>
    end
    a = r;  a(2+ax) = cut;
    c = r;  c(ax) = c(ax) + cut;  c(2+ax) = long - cut;
    todo = [todo; a; c]; %#ok<AGROW>
end
if furniture > 0, rng(furniture, 'twister'), end
for r = rooms'
    for k = 1:round(r(3)*r(4)/10)
        half = .15 + .55*rand(1,2);
        turn = 2*pi*rand*(rand < .3);                 % most furniture stands square to the walls
        margin = norm(half) + .05;
        spot = r(1:2)' + margin + rand(1,2).*(r(3:4)' - 2*margin);
        if any(r(3:4) < 2*margin) || any(vecnorm(doors - spot, 2, 2) < 1.1 + norm(half)), continue, end
        p = place([spot turn], [-1 -1; 1 -1; 1 1; -1 1].*half);
        walls = [walls; p, p([2 3 4 1],:)]; %#ok<AGROW>
    end
end
b.Walls = walls;
b.Rooms = rooms;
end
