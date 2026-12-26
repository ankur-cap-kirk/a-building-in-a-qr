classdef BlobMap
% BLOBMAP  What the robot lines its sweeps up with: every stretch of wall it knows, as one stretched blob.
%   A blob is the centre and spread of the lidar points from one stretch of wall. That
%   places the wall far more exactly than the cells of a grid can.

properties
    Count = zeros(0,1)      % lidar points behind each blob
    Mean  = zeros(0,2)      % centre [x y], metres
    Cov   = zeros(0,3)      % spread of those points [xx yy xy], m^2
end

methods
    function [dir, half, thick] = shape(map)
        % Direction (unit vector), half length and thickness of every blob.
        d = (map.Cov(:,1) - map.Cov(:,2))/2;
        big = (map.Cov(:,1) + map.Cov(:,2))/2 + hypot(d, map.Cov(:,3));
        a = atan2(map.Cov(:,3), d)/2;
        dir = [cos(a) sin(a)];
        half = sqrt(3*big);                  % points spread evenly over +-h have variance h^2/3
        thick = sqrt(max(map.Cov(:,1) + map.Cov(:,2) - big, 0));
    end

    function [id, across, beyond, normal, thick] = nearest(map, q)
        % For each point: its closest blob, the signed distance across that blob,
        % how far the point lies past its end, and the blob's normal and thickness.
        [dir, half, thick] = shape(map);
        dx = q(:,1) - map.Mean(:,1)';
        dy = q(:,2) - map.Mean(:,2)';
        A = dy.*dir(:,1)' - dx.*dir(:,2)';
        B = max(abs(dx.*dir(:,1)' + dy.*dir(:,2)') - half', 0);
        [~, id] = min(A.^2 + B.^2, [], 2);
        k = (1:size(q,1))' + (id-1)*size(q,1);
        across = A(k);
        beyond = B(k);
        normal = [-dir(id,2) dir(id,1)];
        thick = thick(id);
    end

    function pose = align(map, scan, guess)
        % Slide a scan onto the map: Gauss-Newton on the distance from each point
        % to its blob, held near the guess so that the scan cannot slide along a bare corridor.
        pose = guess;
        if isempty(map.Count), return, end
        prior = diag([.03 .03 deg2rad(1)].^-2);
        for k = 0:24
            gate = max(.5*.8^k, .1);         % forgiving at first, strict at the end
            q = place(pose, scan);
            [~, e, beyond, n, thick] = nearest(map, q);
            use = abs(e) < gate & beyond < .15;
            s = hypot(.03, thick(use));      % a fat blob says little about where its wall is
            r = q - pose(1:2);
            J = [n, n(:,2).*r(:,1) - n(:,1).*r(:,2)];
            J = J(use,:)./s;
            step = -(J'*J + prior) \ (J'*(e(use)./s) + prior*(pose - guess)');
            pose = pose + step';
            if gate == .1 && max(abs(step)) < 1e-4, break, end
        end
    end

    function map = add(map, q)
        % Fold one sweep of map-frame points, in sweep order, into the blobs.
        fresh = true(size(q,1), 1);
        if ~isempty(map.Count)
            [id, across, beyond] = nearest(map, q);
            [~, half] = shape(map);
            on = abs(across) < .07 & beyond < .25 & half(id) + beyond < 2.4;
            fresh = ~on & ~(abs(across) < .12 & beyond < .1);
            [k, ~, g] = unique(id(on));
            [n, m, C] = moments(q(on,:), g);
            [n, m, C] = fuse(map.Count(k), map.Mean(k,:), map.Cov(k,:), n, m, C);
            map.Count(k) = min(n, 400);      % capped so that old blobs can still be corrected
            map.Mean(k,:) = m;
            map.Cov(k,:) = C;
        end
        g = straightPieces(q, fresh);
        [n, m, C] = moments(q(g > 0,:), g(g > 0));
        map.Count = [map.Count; n];
        map.Mean = [map.Mean; m];
        map.Cov = [map.Cov; C];
    end
end
end

function [n, m, C] = moments(q, g)
% Count, mean and covariance of the points in each group g = 1, 2, ...
if isempty(g), n = zeros(0,1); m = zeros(0,2); C = zeros(0,3); return, end
n = accumarray(g, 1);
m = [accumarray(g, q(:,1)) accumarray(g, q(:,2))]./n;
d = q - m(g,:);
C = [accumarray(g, d(:,1).^2) accumarray(g, d(:,2).^2) accumarray(g, d(:,1).*d(:,2))]./n;
end

function [n, m, C] = fuse(n1, m1, C1, n2, m2, C2)
% Count, mean and covariance of two groups of points taken together.
n = n1 + n2;
m = (n1.*m1 + n2.*m2)./n;
d = m1 - m2;
C = (n1.*C1 + n2.*C2)./n + n1.*n2./n.^2.*[d.^2 d(:,1).*d(:,2)];
end

function g = straightPieces(q, use)
% Number the runs of neighbouring points that form nearly straight pieces
% (0 = not part of one), splitting each run at its sharpest corner.
g = zeros(size(q,1), 1);
i = find(use);
cut = find(diff(i) > 1 | vecnorm(diff(q(i,:)), 2, 2) > .25);
todo = [[1; cut+1] [cut; numel(i)]];
pieces = 0;
while ~isempty(todo)
    r = i(todo(end,1):todo(end,2));
    first = todo(end,1);
    todo(end,:) = [];
    if numel(r) < 4, continue, end
    p = q(r,:) - q(r(1),:);
    [bend, k] = max(abs(p(:,1)*p(end,2) - p(:,2)*p(end,1))/max(norm(p(end,:)), eps));
    if bend > .08 && numel(r) >= 8
        todo = [todo; first, first+k-1; first+k-1, first+numel(r)-1]; %#ok<AGROW>
    else
        pieces = pieces + 1;
        g(r) = pieces;
    end
end
[~, ~, h] = unique([0; g]);                  % shared corner points can empty a piece
g = h(2:end) - 1;
end
