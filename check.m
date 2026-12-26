function check
% CHECK  Do the main parts still work? Takes a few seconds and stops at the first problem.

% QR codes of all sizes, half of them links: MATLAB's own reader fails on about 1 in 20, so saveQR can try 8 patterns
rng(1, 'twister')
for n = [1 25 100 400 729 1500 2500]
    text = GridMap.Alphabet(randi(43, 1, n));
    if mod(n, 2) == 0, text = [GridMap.Page '#' text]; end %#ok<AGROW>
    ok = false(1, 8);
    for rank = 1:8
        ok(rank) = isequal(char(readBarcode(picture(text, rank), "QR-CODE")), text);
    end
    assert(nnz(ok) >= 5, 'Only %d of 8 QR codes with %d letters could be read.', nnz(ok), n)
end
fails(@() qrEncode(repmat('A', 1, 4297)), 'qrEncode:tooLong')
fails(@() qrEncode(['caf' 233]), 'qrEncode:alphabet')
assert(isequal(size(qrEncode('HELLO WORLD')), [21 21]) && isequal(size(qrEncode('hello world!')), [21 21]) && size(qrEncode(repmat('A', 1, 1300)), 1) == 105)

% A small building: the first robot maps it, driving on floor and seeing walls
b = simBuilding(3, 15);
d = simDrive(b, 4);
[map, path] = slam(d.Scans, d.Odometry);
home = place(path(1,:), seenFrom(d.Truth(1,:), [0 0 0]));   % where the building lies on the robot's map
truth = place(home, d.Truth);
assert(rms(vecnorm(path(:,1:2) - truth(:,1:2), 2, 2)) < .1, 'The first robot lost its way.')
assert(abs(sin(2*home(3))) < sind(3), 'The walls do not run along the cells.')
in = @(q) map.Odds(sub2ind(size(map.Odds), floor((q(:,1) - map.Corner(1))/map.Cell) + 1, floor((q(:,2) - map.Corner(2))/map.Cell) + 1));
assert(all(in(path) < 0))
assert(mean(in(place(path(end,:), d.Scans{end})) > 0) > .8)

% Packing keeps every cell, in this map and in small random ones
maps = {map};
for k = 1:60
    odd = GridMap;
    odd.Corner = randi([-9999 9999], 1, 2)/100;
    odd.Odds = floor(3*rand(randi(15, 1, 2)).^(k/20)) - 1;
    if any(odd.Odds, 'all'), maps{end+1} = odd; end %#ok<AGROW>
end
for m = maps
    [r, c] = find(m{1}.Odds);
    again = GridMap.unpack(pack(m{1}));
    assert(isequal(again.Odds, sign(m{1}.Odds(min(r):max(r), min(c):max(c)))))
    assert(norm(again.Corner - m{1}.Corner - ([min(r) min(c)] - 1)*m{1}.Cell) < 1e-6)

    % The map for phones keeps every wall, and has floor only where floor was seen
    fine = padarray(sign(m{1}.Odds), mod(-size(m{1}.Odds), 2), 0, 'post');
    wide = kron(coarser(m{1}).Odds, ones(2));
    assert(all(wide(fine > 0) > 0) && all(wide >= 0 | imdilate(fine < 0, ones(3)), 'all'))
end

% The code on the page holds the address in GridMap.m and the map of the game
text = readBarcode(imread("media/real_code.png"), "QR-CODE");
assert(startsWith(text, GridMap.Page + "#") && contains(fileread("media/robots.js"), extractAfter(text, GridMap.Page + "#")), 'media/real_code.png or media/robots.js is out of date: run realBuilding.')

% The page unpacks the same squares, and knows the right answers of its game
[missing, ~] = system('node --version');
if missing
    disp('Node.js is not installed, so page.js was not checked.')
else
    squares = cellfun(@(m) struct('letters', letters(m), 'cells', char(sign(m.Odds(:)') + '1'), 'size', size(m.Odds)), ...
        cellfun(@(m) GridMap.unpack(pack(m)), [maps {coarser(map)}], 'UniformOutput', false), 'UniformOutput', false);
    file = [tempname '.json'];
    writelines(jsonencode(squares), file)
    [bad, text] = system("node check.js " + file);
    delete(file)
    assert(~bad, text)
end

% So does a real picture of a QR code
file = [tempname '.png'];
map.saveQR(file);
known = GridMap.loadQR(file);
assert(isequal(known, GridMap.unpack(pack(map))), 'The QR code did not give back the map that went in.')
imwrite(imread(file) > 128, file)                            % the same picture with 1 bit per pixel
assert(isequal(GridMap.loadQR(file), known))

% Pictures that hold no map, and maps that hold nothing, are refused
for text = {'HTTPS://EXAMPLE.COM', 'HTTPS://EXAMPLE.COM/12'}
    imwrite(picture(text{1}, 1), file)
    fails(@() GridMap.loadQR(file), 'GridMap:notAMap')
end
imwrite(255*ones(200, 'uint8'), file)
fails(@() GridMap.loadQR(file), 'GridMap:unreadable')
fails(@() pack(GridMap), 'GridMap:empty')
eighths = map;
eighths.Cell = .125;
fails(@() pack(eighths), 'GridMap:cell')
delete(file)

% Drawing copes with a sweep of one point, even one right at the robot
for p = {[0 0], [.05 0], [2 0]}
    dot = add(GridMap, [1 1 0], p{1});
    assert(nnz(dot.Odds > 0) == 1)
end

% A cell that was hit once and crossed twice does not count as never seen
tie = GridMap;
for x = [1 3 3], tie = add(tie, [0 0 0], [x 0]); end
assert(tie.Odds(11) ~= 0)

% A log file gives back the sweeps in it, but not those of a robot that stands still, one that hit nothing or a line cut short
file = [tempname '.log'];
f = fopen(file, 'w');
fprintf(f, 'PARAM robot_length 0.47 nohost 0\n');
fprintf(f, 'FLASER 4 1 2 82 3 %g 0 0 %g 0 0 10 host 7\n', [5 5 6; 0 .1 .3]);
fprintf(f, 'FLASER 4 82 82 82 82 9 0 0 9 0 0 10 host 7\nFLASER 4 1 2');
fclose(f);
log = readLog(file);
assert(norm(log.Odometry - [0 0 0; 1 0 0]) < 1e-9)
assert(norm(log.Scans{2} - [0 -1; sqrt([2 2; 4.5 4.5]).*[1 -1; 1 1]]) < 1e-9)      % from right to left, without the beam that hit nothing
gzip(file)
assert(isequal(readLog(file + ".gz"), log))
delete(file, file + ".gz")

% A robot that sees nothing at first carries on, and one that sees nothing at all is not sure
nothing = zeros(0, 2);
wall = @(x) [x*ones(20, 1), linspace(-1, 1, 20)'];
[~, short] = slam({nothing, wall(3), wall(2.75)}, [0 0 0; .25 0 0; .25 0 0]);
assert(norm(short(3,:) - [.5 0 0]) < .01)
[~, sure] = lostRobot(known, {nothing}, [0 0 0]);
assert(~sure)

% A lost robot finds itself in the map from the code, in the size for phones
rng(2, 'twister')
lost = simDrive(b, 5, 15*rand(3, 2));
n = min(17, numel(lost.Scans));
[pose, sure] = lostRobot(coarser(known), lost.Scans(1:n), lost.Odometry(1:n,:));
truth = place(home, lost.Truth(n,:));
assert(sure && norm(pose(1:2) - truth(1:2)) < .25 && cos(pose(3) - truth(3)) > cosd(5), 'The lost robot is still lost.')
disp('All tests passed.')
end

function P = picture(text, rank)
% A QR code the way a scanner likes it: 8 pixels per square and a white border.
P = uint8(255*kron(padarray(~qrEncode(text, rank), [4 4], true), ones(8)));
end

function fails(f, id)
% The call must stop with exactly this error.
try
    f();
catch e
    assert(strcmp(e.identifier, id), 'Expected %s but got: %s', id, e.message)
    return
end
error('check:noError', 'Expected the error %s, but nothing went wrong.', id)
end
