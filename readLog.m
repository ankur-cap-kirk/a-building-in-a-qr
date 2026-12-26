function d = readLog(file)
% READLOG  The drive of a real robot from a CARMEN log file, with the same names as SIMDRIVE gives, as a table.
%   d.Scans{k}       what its laser saw, points in the laser's frame
%   d.Odometry(k,:)  what its wheels claim happened since sweep k-1
%   d.Wheels(k,:)    where it was according to this log: by its wheels, or as somebody corrected it later
%   One sweep is kept for every 25 cm or 10 degrees by the wheels, so a corrected log gives the same ones.
if endsWith(file, ".gz")
    file = char(gunzip(file, tempname));
    clean = onCleanup(@() rmdir(fileparts(file), 's'));
end
lines = readlines(file);
d = table(cell(0, 1), zeros(0, 3), zeros(0, 3), 'VariableNames', {'Scans', 'Odometry', 'Wheels'});
last = nan(1, 3);
for line = lines(startsWith(lines, "FLASER "))'
    v = sscanf(extractAfter(line, "FLASER "), '%f')';        % how many beams, their lengths, where the laser was, where the robot was, when
    if isempty(v) || numel(v) < v(1) + 8, continue, end      % the last line can be cut short
    n = v(1);
    far = v(2:n+1)';
    ok = far > .05 & far < 12;                               % a beam that hit nothing reads 82 m
    wheels = v(n+5:n+7);
    if ~any(ok) || (norm(wheels(1:2) - last(1:2)) < .25 && abs(sin((wheels(3) - last(3))/2)) < sind(5)), continue, end
    last = wheels;
    pose = v(n+2:n+4);
    move = [0 0 0];
    if ~isempty(d), move = seenFrom(d.Wheels(end,:), pose); end
    a = ((0:n-1)' - floor(n/2))*pi/(n - mod(n, 2));          % shortcut: half a turn from right to left, as these logs do not say; look it up for other lasers
    d(end+1,:) = {{far(ok).*[cos(a(ok)) sin(a(ok))]}, move, pose}; %#ok<AGROW>
end
assert(~isempty(d), 'readLog:noSweeps', 'There are no laser sweeps in this file.')
end
