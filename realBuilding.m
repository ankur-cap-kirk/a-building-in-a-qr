function realBuilding
% REALBUILDING  Every number in the README's table about the real building, from the recording in the data folder.
%   It also draws the map of the whole drive into media/real_map.png, and makes the code
%   (media/real_code.png) and the game (media/robots.js) for the page in index.html.
if canUseParallelPool && isempty(gcp('nocreate')), parpool('Threads'); end
d = readLog("data/fr079.log.gz");
d.Truth = readLog("data/fr079-sm.log.gz").Wheels;                     % nobody measured it: this is the path as the researcher who made the recording corrected it
n = numel(d.Scans);

% The whole drive makes one map, and each half of it another one
part = {1:n, 1:ceil(n/2), ceil(n/2)+1:n};
M = cell(1, 3);  P = M;
parfor i = 1:3, [M{i}, P{i}] = slam(d.Scans(part{i}), d.Odometry(part{i},:)); end %#ok<PFBNS>
off = offBy(P{1}, d.Truth);
small = coarser(M{1});
file = [tempname '.png'];
imwrite(uint8(small.Odds + 1), gray(3), file, 'BitDepth', 2)           % the same map as an ordinary picture
fprintf('\nThe whole drive: %.0f m. Its map: %d bytes, a code %d squares wide. The same map as a PNG: %d bytes\n', ...
    sum(vecnorm(d.Odometry(:,1:2), 2, 2)), numel(pack(small)), size(qrEncode(link(small)), 1), dir(file).bytes);
fprintf('Distance from the corrected path: %.1f cm (RMS), %.1f cm (most). With wheels alone %.1f m\n', 100*rms(off), 100*max(off), rms(offBy(d.Wheels, d.Truth)));
imwrite(kron(uint8(127.5*(1 - flipud(small.Odds'))), ones(8, 'uint8')), "media/real_map.png")

% Lost robots get the map of one half, out of its QR code, and wake up at every sweep of the other half
lost = zeros(0, 3);                                                   % its map, its first sweep, and how far that is from the path of the robot that drew the map
home = zeros(3);
code = ["", "media/real_code.png", file];
for i = 2:3
    saveQR(coarser(M{i}), code(i));
    M{i} = GridMap.loadQR(code(i));
    [~, home(i,:)] = offBy(P{i}, d.Truth(part{i},:));
    for k = part{5-i}, lost(end+1,:) = [i, k, min(vecnorm(d.Truth(part{i},1:2) - d.Truth(k,1:2), 2, 2))]; end %#ok<AGROW>
end
delete(file)

% The page has the map of the first half, and four lost robots of the second half are its game: what each has seen so far, and what it made of that
robots = cell(1, 4);                                                  % picked by hand: three that people can find, and the one of the clip in a bare corridor
start = [787 674 850 656];
for j = 1:4
    for n = 1:4:21
        k = start(j):start(j)+n-1;
        [~, sure, places, own, path] = lostRobot(M{2}, d.Scans(k), d.Odometry(k,:));
        [x, y] = ndgrid(own.Corner(1) + own.Cell*((1:size(own.Odds,1)) - .5), own.Corner(2) + own.Cell*((1:size(own.Odds,2)) - .5));
        for i = 1:n                                                   % far away there are gaps between the beams: fill them
            seen = place(path(i,:), [0 0; d.Scans{k(i)}]);
            own.Odds(own.Odds == 0 & inpolygon(x, y, seen(:,1), seen(:,2))) = -1;
        end
        places = places(places(:,4) > places(1,4) - .1, 1:3);
        robots{j}{end+1} = struct('piece', letters(coarser(own)), 'me', round(path(n,:), 3), 'sure', sure, ...
            'metres', round(sum(vecnorm(d.Odometry(k(2:n),1:2), 2, 2)), 1), ...
            'truth', round(place(home(2,:), d.Truth(k(n),:)), 3), 'places', {num2cell(round(places, 2), 2)});
    end
end
writelines("const page = " + jsonencode(struct('letters', letters(M{2}), 'robots', {robots})) + ";", "media/robots.js")

% All the others: how many find themselves?
after = nan(size(lost,1), 1);  miss = after;
parfor j = 1:numel(after)
    i = lost(j,1);
    k = lost(j,2):part{5-i}(end); %#ok<PFBNS>
    [after(j), miss(j)] = dropRobot(M{i}, d(k,:), home(i,:)); %#ok<PFBNS>
end
sure = ~isnan(after);
fprintf('Lost robots: %d of %d became sure, %d of them at first sight, the last after %.0f m; wrong %d, the others typically %.1f cm off\n', ...
    nnz(sure), numel(sure), nnz(after == 0), max(after), nnz(miss == inf), 100*median(miss(isfinite(miss))));
bad = ~isfinite(miss);
fprintf('%d of the %d that were wrong or never sure woke up more than 2 m from where the robot that drew their map had driven\n', nnz(bad & lost(:,3) > 2), nnz(bad));
end

function [off, home] = offBy(path, truth)
% Distance between two paths at every sweep, after moving the second onto the first as well as possible.
p = path(:,1:2)*[1; 1i];
t = truth(:,1:2)*[1; 1i];
turn = angle(sum(conj(t - mean(t)).*(p - mean(p))));
home = [mean(path(:,1:2)) - place([0 0 turn], mean(truth(:,1:2))), turn];
moved = place(home, truth);
off = vecnorm(path(:,1:2) - moved(:,1:2), 2, 2);
end
