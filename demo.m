function demo(building, robot, clip)
% DEMO  The whole story in one building: map it, turn the map into a QR code, get lost, read the code.
%   demo(12, 3) does it in simulated building 12 with lost robot 3. Any two whole numbers from 0 up will do.
%   demo("data/fr079.log.gz", 211) does it in a real building, from a robot's recording: the first half
%   of the drive makes the map, and the lost robot wakes up 211 sweeps into the second half.
%   demo(103, 24, "media/demo") records media/demo.gif, media/demo.mp4 and media/demo_code.png.
arguments
    building = 103
    robot (1,1) double = 24
    clip (1,1) string = ""
end

% Two drives: the first robot's, past every room it can get into, and the lost one's
if isnumeric(building)
    who = 'A simulated robot';
    b = simBuilding(building);
    d = simDrive(b, 1000 + building);
    rng(robot, 'twister')
    lost = simDrive(b, 2000 + robot, max(b.Walls(:))*rand(3,2));
else
    who = 'From a recording: a real robot';
    d = readLog(building);
    half = ceil(numel(d.Scans)/2);
    assert(robot >= 1 && half + robot <= numel(d.Scans), 'demo:robot', 'In this recording, lost robots have numbers from 1 to %d.', numel(d.Scans) - half)
    disp('Mapping the whole recording first, to have something to check the lost robot against.')
    [~, d.Truth] = slam(d.Scans, d.Odometry);             % nobody measured it: this is where a robot that never gets lost thinks it is
    lost = d(half+robot:end,:);
    d = d(1:half,:);
end
[~, start] = slam(d.Scans(1), d.Odometry(1,:));
home = place(start, seenFrom(d.Truth(1,:), [0 0 0]));     % where the building lies on its map: only to frame the picture and check the answer
seen = cellfun(@place, num2cell(place(home, d.Truth), 2), d.Scans, 'UniformOutput', false);
seen = vertcat(seen{:});
frame = [min(seen); max(seen)] + [-.5; .5];

% The stage: the map, and on its right or, if the building is long, below it the QR code and what the lost robot has seen
if diff(frame(:,1)) < 2*diff(frame(:,2))
    stage = [1280 720];  big = [60 42 620 620];  small = [744 118 484 484];  words = [736 30 500 34];
else
    stage = [1280 900];  big = [60 432 1190 396];  small = [60 42 322 322; 928 42 322 322];  words = [390 190 500 34];
end
fit = 1;
if clip == ""                                             % a small screen gets a smaller stage
    screen = get(groot, 'ScreenSize');
    fit = min([1, (screen(3:4) - [80 170])./stage]);
    stage = fit*stage;  big = fit*big;  small = fit*small;  words = fit*words;
end
fig = figure('Color', 'w', 'Position', [60 60 stage], 'MenuBar', 'none', 'ToolBar', 'none', ...
    'Name', 'A Building in a QR Code', 'NumberTitle', 'off', 'Visible', clip == "");
caption = annotation(fig, 'textbox', 'Units', 'pixels', 'Position', [20 stage(2)-38 stage(1)-40 36], 'LineStyle', 'none', ...
    'FontSize', 19, 'FontWeight', 'bold', 'Color', 'k', 'VerticalAlignment', 'middle', 'HorizontalAlignment', 'center');
note = annotation(fig, 'textbox', 'Units', 'pixels', 'Position', words, 'LineStyle', 'none', ...
    'FontSize', 15, 'Color', [.3 .3 .3], 'HorizontalAlignment', 'center');
left = panel(fig, big, 'Occupancy Grid');
axis(left.Axes, reshape(frame, 1, []))
code = panel(fig, small(1,:), 'The map as a QR code');
set(code.Axes, 'XColor', 'w', 'YColor', 'w', 'XTick', [], 'YTick', [])
fontsize(fig, scale=fit)
if clip ~= ""
    video = VideoWriter(clip + ".mp4", 'MPEG-4');
    video.FrameRate = 15;
    open(video)
    palette = (0:32)'/32*[1 1 1];
    for from = [0 .5 1]
        palette = [palette; from + (1:10)'/10*(left.Trail.Color - from); from + (1:10)'/10*(left.Robot.FaceColor - from)]; %#ok<AGROW>
    end
end
last = [];

% The first robot draws the map
every = ceil(numel(d.Scans)/110);
caption.String = [who ' maps a building, starting with an empty map.'];
map = slam(d.Scans, d.Odometry, @mapping);

% The map becomes a picture of a QR code, the only thing the lost robot gets
file = [tempname '.png'];
if clip ~= "", file = clip + "_code.png"; end
map = coarser(map);
map.saveQR(file);
known = GridMap.loadQR(file);
if clip == "", delete(file), end
caption.String = 'The whole map fits in one QR code.';
show(left, known)
grab(40)

caption.String = 'A lost robot wakes up somewhere inside. All it has is the code.';
title(left.Axes, 'Occupancy Grid, read from the code', 'Color', 'k')
if size(small, 1) == 1, delete(code.Axes), end            % its place is needed
right = panel(fig, small(end,:), 'What the lost robot has seen');
axis(right.Axes, [-12 12 -12 12])
set(right.Axes, 'XTick', -10:5:10, 'YTick', -10:5:10)
fontsize(right.Axes, scale=fit)
note.String = '';
for n = 1:min(61, numel(lost.Scans))                      % no longer than in dropRobot
    [pose, sure, places, own, path] = lostRobot(known, lost.Scans(1:n), lost.Odometry(1:n,:));
    show(right, own, path, lost.Scans{n})
    if n == 1, grab(90), end
    if sure, break, end
    robots(left.Robot, places, (places(:,4)/places(1,4)).^4)
    note.String = sprintf('Not sure yet. Places that fit about equally well: %d', nnz(places(:,4) > places(1,4) - .1));
    grab(4 + 26*(n == 1))
end
truth = place(home, lost.Truth(n,:));
off = norm(pose(1:2) - truth(1:2));
metres = sum(vecnorm(lost.Odometry(2:n,1:2), 2, 2));
if sure
    way = 'One look is enough: it';
    if n > 1, way = sprintf('After driving %.2g m it', metres); end
    caption.String = sprintf('%s knows where it is, to within %.0f cm.', way, ceil(100*off));
    if off > .5 || cos(pose(3) - truth(3)) < cosd(10), caption.String = 'It is sure, but it is wrong.'; end
    note.String = 'However you turn this picture, it fits in only one place.';
    show(left, known, place(pose, seenFrom(path(n,:), path)), lost.Scans{n})
else
    caption.String = 'It never became sure where it is.';
end
grab(90)
if clip ~= "", close(video), close(fig), end
fprintf('Map: %d bytes. The lost robot drove %.2g m, was sure: %d, and is %.1f cm off.\n', numel(pack(known)), metres, sure, 100*off);

    function mapping(k, map, path)
        if mod(k, every) > 0 && k < numel(d.Scans), return, end
        show(left, map, path, d.Scans{k})
        if mod(k, 16*every) == every || k == numel(d.Scans)        % a new code in every picture would only flicker
            M = qrEncode(link(coarser(map)));
            set(code.Map, 'CData', flipud(~M), 'XData', [1 size(M,1)], 'YData', [1 size(M,1)])
            axis(code.Axes, [.5 size(M,1)+.5 .5 size(M,1)+.5])
            note.String = sprintf('%d bytes after %.0f m', numel(pack(coarser(map))), sum(vecnorm(diff(path(:,1:2)), 2, 2)));
        end
        grab(1)
    end

    function grab(n)
        % Show the picture for n/15 seconds, and record it if asked to.
        drawnow
        if clip == "", pause(n/15), return, end
        picture = imresize(frame2im(getframe(fig)), fliplr(stage));
        for r = 1:n, writeVideo(video, picture), end
        now = rgb2ind(imresize(picture, .75), palette, 'nodither');
        if isempty(last)
            imwrite(now, palette, clip + ".gif", 'DelayTime', n/15, 'LoopCount', inf)
        else                                               % store only what changed; the rest stays see-through
            same = size(palette, 1);
            changed = now;
            changed(now == last) = same;
            imwrite(changed, [palette; 1 0 1], clip + ".gif", 'DelayTime', n/15, 'WriteMode', 'append', 'TransparentColor', same, 'DisposalMethod', 'leaveInPlace')
        end
        last = now;
    end
end

function p = panel(fig, box, name)
% Axes that show a map with a robot on it: what it sees, the way it came, and where it is.
blue = [.2 .35 .85];  red = [.88 .2 .1];
p.Axes = axes(fig, 'Units', 'pixels', 'Position', box, 'Color', [.5 .5 .5], 'CLim', [0 1], 'Colormap', gray(256), ...
    'NextPlot', 'add', 'DataAspectRatio', [1 1 1], 'Box', 'on', 'Layer', 'top', 'FontSize', 11, 'XColor', 'k', 'YColor', 'k', 'YDir', 'normal');
p.Map = image(p.Axes, 'CData', .5, 'CDataMapping', 'scaled');
p.View = patch(p.Axes, nan, nan, blue, 'FaceAlpha', .3, 'EdgeColor', 'none');
p.Trail = plot(p.Axes, nan, nan, 'Color', blue, 'LineWidth', 1.5);
p.Robot = patch(p.Axes, nan, nan, red, 'EdgeColor', 'none', 'FaceAlpha', 'flat', 'AlphaDataMapping', 'none', 'FaceVertexAlphaData', 1);
title(p.Axes, name, 'Color', 'k', 'FontSize', 13)
xlabel(p.Axes, 'X [meters]')
ylabel(p.Axes, 'Y [meters]')
end

function show(p, map, path, scan)
% Draw a map in white, black and grey, and the robot at the end of its path if there is one.
n = size(map.Odds);
set(p.Map, 'CData', .5 - sign(map.Odds')/2, 'XData', map.Corner(1) + map.Cell*[.5 n(1)-.5], 'YData', map.Corner(2) + map.Cell*[.5 n(2)-.5])
if nargin < 3, path = nan(1,3);  scan = nan(1,2); end
sweep = place(path(end,:), scan);
set(p.View, 'XData', sweep(:,1), 'YData', sweep(:,2))
set(p.Trail, 'XData', path(:,1), 'YData', path(:,2))
robots(p.Robot, path(end,:), 1)
end

function robots(h, poses, strength)
% An arrowhead at each pose, fainter where strength is lower.
xy = zeros(4, size(poses,1), 2);
for k = 1:size(poses,1)
    xy(:,k,:) = reshape(place(poses(k,1:3), [.9 0; -.6 .5; -.3 0; -.6 -.5]), 4, 1, 2);
end
set(h, 'XData', xy(:,:,1), 'YData', xy(:,:,2), 'FaceVertexAlphaData', strength)
end
