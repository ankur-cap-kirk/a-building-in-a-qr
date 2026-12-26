function R = benchmark(seeds, robots)
% BENCHMARK  The numbers in the README's table about the simulation, from random buildings that played no part in writing the code.
%   (Some of those with numbers up to 700 did.) benchmark(701:703) gives a quicker first impression.
arguments
    seeds (1,:) double = 701:720
    robots (1,1) double = 10                          % lost robots per building
end
if canUseParallelPool && isempty(gcp('nocreate')), parpool('Threads'); end
nB = numel(seeds);
nR = nB*robots;
assert(nB > 1, 'It takes two buildings to hand a robot the wrong code.')

% The first robot drives past every room it can get into, in every building, and draws the map
B = cell(nB, 1);  M = B;
metres = zeros(nB, 1);  wheels = metres;  off = metres;
home = zeros(nB, 3);                                  % where the building lies on the robot's map: only to check the answers
parfor i = 1:nB
    B{i} = simBuilding(seeds(i));
    d = simDrive(B{i}, 1000 + seeds(i));
    [M{i}, path] = slam(d.Scans, d.Odometry);
    home(i,:) = place(path(1,:), seenFrom(d.Truth(1,:), [0 0 0]));
    metres(i) = size(path, 1)/4;
    wheels(i) = offBy(d.Wheels, d.Truth);
    off(i) = offBy(path, place(home(i,:), d.Truth));
end
R = table(seeds(:), metres, wheels, off, 'VariableNames', {'building', 'metres', 'wheels', 'path'});

% From here on, the maps are what comes back out of a picture of a QR code
file = [tempname '.png'];
for i = 1:nB
    M{i} = coarser(M{i});
    R.bytes(i) = numel(pack(M{i}));
    R.squares(i) = size(qrEncode(M{i}.link), 1);
    imwrite(uint8(sign(M{i}.Odds) + 1), gray(3), file, 'BitDepth', 2)          % the same map as an ordinary picture
    R.png(i) = dir(file).bytes;
    M{i}.saveQR(file);
    M{i} = GridMap.loadQR(file);
end
delete(file)

% Lost robots are dropped anywhere a robot can drive. They look, and drive on 1 m at a time until they are sure,
% first in the building of the code, then after all its furniture has been replaced, and
% then in a building that the code does not belong to, where they never should be sure.
after = nan(nR, 3);  final = after;
parfor j = 1:3*nR
    [r, kind] = ind2sub([nR 3], j);
    i = mod(r-1, nB) + 1;
    b = B{i}; %#ok<PFBNS>
    if kind == 2, b = simBuilding(seeds(i), 30, 1); end %#ok<PFBNS>
    m = M{mod(i-1 + (kind == 3), nB) + 1}; %#ok<PFBNS>
    rng(5000 + 100*seeds(i) + r, 'twister');
    d = simDrive(b, 6000 + 100*seeds(i) + r, 30*rand(3,2));
    [after(j), final(j)] = dropRobot(m, d, home(i,:)); %#ok<PFBNS>
end
R.lost = reshape(after, nB, robots, 3);               % metres until each lost robot was sure, NaN if never
R.miss = reshape(final, nB, robots, 3);               % how far off it was then, Inf if in the wrong place

fprintf('\n%d buildings, drives of about %.0f m\n', nB, median(R.metres));
fprintf('Error of the path: %.1f cm (typical), %.1f cm (worst). With wheels alone %.1f m\n', 100*median(R.path), 100*max(R.path), median(R.wheels));
fprintf('Bytes in the QR code: %.0f (typical), %.0f (most), %.0f squares wide. The same map as a PNG: %.0f\n', median(R.bytes), max(R.bytes), median(R.squares), median(R.png));
name = {'Lost robots', 'The same after all furniture was replaced', 'The same with the code of another building'};
for kind = 1:3
    s = ~isnan(after(:,kind));
    right = isfinite(final(:,kind));
    fprintf('%s: %d of %d became sure', name{kind}, nnz(s), nR);
    if any(s), fprintf(', %d of them at first sight, the last after %.0f m; wrong %d', nnz(after(:,kind) == 0), max(after(:,kind)), nnz(s & ~right)), end
    if any(right), fprintf(', the others typically %.1f cm off', 100*median(final(right,kind))), end
    fprintf('\n')
end
if nargout == 0, clear R, end
end

function e = offBy(path, truth)
e = rms(vecnorm(path(:,1:2) - truth(:,1:2), 2, 2));
end
