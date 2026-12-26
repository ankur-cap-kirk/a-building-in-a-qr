classdef GridMap
% GRIDMAP  The map: an occupancy grid. White is floor, black is wall, grey was never seen.
%   saveQR turns it into a picture of a QR code, and loadQR gets back every single cell.
%   The code is a web link with the map after the #, so a phone that scans it can draw the map too.

properties
    Cell = .1               % size of a cell, metres
    Corner = [0 0]          % where the first cell starts, metres
    Odds = zeros(0, 0)      % evidence in each cell: above 0 wall, below 0 floor, 0 never seen
end

properties (Constant)
    Page = 'https://ankur-cap-kirk.github.io/a-building-in-a-qr/'  % where index.html is: the code opens the map there
    Alphabet = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ$*+-./:'       % letters that a QR code packs into 5.5 bits each and a link may hold
end

methods
    function map = add(map, pose, scan)
        % Draw one sweep made at this pose: beams cross floor, and each one ends at a wall.
        if isempty(scan), return, end
        c = map.Cell;
        ends = place(pose, scan);
        lo = min([ends; pose(1:2)], [], 1);
        hi = max([ends; pose(1:2)], [], 1);
        if isempty(map.Odds), map.Corner = floor(100*lo)/100; end          % whole centimetres, as pack stores them
        before = max(ceil((map.Corner - lo)/c), 0);
        after = max(floor((hi - map.Corner)/c) + 1 - size(map.Odds), 0);
        map.Odds = padarray(padarray(map.Odds, before, 'pre'), after, 'post');
        map.Corner = map.Corner - before*c;
        far = vecnorm(scan, 2, 2);
        [beam, step] = find((c/2:c/2:max(far)) < far - c);                 % every half cell along each beam
        crossed = place(pose, scan(beam(:),:)./far(beam(:)).*step(:)*c/2);
        wall = under(map, ends);
        free = under(map, crossed) & ~wall;
        map.Odds = map.Odds + 2*wall - free;
        map.Odds(map.Odds == 0 & (wall | free)) = .5;                      % a tie must not look like never seen
        map.Odds = min(max(map.Odds, -20), 20);                            % so that it can still change its mind
    end

    function map = coarser(map)
        % The same map in cells twice as wide, for a code that phones can read. Wall wins over floor, and floor over never seen.
        s = padarray(sign(map.Odds), mod(-size(map.Odds), 2), 0, 'post');
        four = cat(3, s(1:2:end,1:2:end), s(2:2:end,1:2:end), s(1:2:end,2:2:end), s(2:2:end,2:2:end));
        wall = any(four > 0, 3);
        free = any(four < 0, 3) & ~wall;
        free = free & imopen(free | wall, ones(5));                        % leaves out slivers of floor, which take many bytes
        map.Odds = wall - free;
        map.Cell = 2*map.Cell;
    end

    function bytes = pack(map)
        % The map as bytes: a header of 11, then all the cells, squeezed.
        [r, c] = find(map.Odds);
        assert(~isempty(r), 'GridMap:empty', 'There is nothing in this map yet.');
        assert(abs(100*map.Cell - round(100*map.Cell)) < 1e-6 && map.Cell < 2.56, 'GridMap:cell', 'Cells must be whole centimetres, 2.55 m at most.');
        cells = sign(map.Odds(min(r):max(r), min(c):max(c)));
        corner = round(100*(map.Corner + ([min(r) min(c)] - 1)*map.Cell));
        assert(max(abs(corner)) < 2^15, 'GridMap:tooFar', 'The map starts further than 327 m from the origin.');
        bytes = [uint8('GM'), uint8(100*map.Cell), typecast(uint16(size(cells)), 'uint8'), typecast(int16(corner), 'uint8'), recode(cells)];
    end

    function text = letters(map)
        % The packed map in the letters of a link: every 2 bytes become 3 letters.
        b = double(pack(map));
        v = [256 1]*reshape([b zeros(1, mod(numel(b), 2))], 2, []);
        text = reshape(GridMap.Alphabet([mod(v,43); mod(floor(v/43),43); floor(v/43^2)] + 1), 1, []);
    end

    function text = link(map)
        text = [GridMap.Page '#' letters(map)];
    end

    function saveQR(map, file)
        % Write the map as a picture of one QR code, and make sure it can be read.
        text = link(map);
        for rank = 1:8                       % about 1 code in 20 defeats readBarcode; the next best pattern fixes it
            M = qrEncode(text, rank);
            white = true(size(M) + 8);       % the quiet border scanners need
            white(5:end-4, 5:end-4) = ~M;
            picture = uint8(255*kron(white, ones(8)));
            if isequal(char(readBarcode(picture, "QR-CODE")), text)
                imwrite(picture, file);
                return
            end
        end
        error('GridMap:unreadable', 'Could not make a readable QR code for this map.');
    end
end

methods (Static)
    function map = unpack(bytes)
        assert(numel(bytes) >= 11 && isequal(bytes(1:2), uint8('GM')), 'GridMap:notAMap', 'These bytes do not hold a map.');
        map = GridMap;
        map.Cell = double(bytes(3))/100;
        map.Corner = double(typecast(bytes(8:11), 'int16'))/100;
        map.Odds = recode(bytes(12:end), double(typecast(bytes(4:7), 'uint16')));
    end

    function map = loadQR(file)
        % Read a map back from a picture of its QR code.
        text = char(readBarcode(im2gray(im2double(imread(file))), "QR-CODE"));
        assert(~isempty(text), 'GridMap:unreadable', 'No QR code could be read in %s.', file);
        text = regexprep(text, '^.*#', '');
        [known, v] = ismember(text, GridMap.Alphabet);
        assert(all(known) && mod(numel(text), 3) == 0, 'GridMap:notAMap', 'The QR code in %s does not hold a map.', file);
        v = [1 43 43^2]*reshape(v - 1, 3, []);
        map = GridMap.unpack(uint8(reshape([floor(v/256); mod(v, 256)], 1, [])));
    end
end
end

function M = under(map, q)
% The cells that these map-frame points fall in.
k = min(max(floor((q - map.Corner)/map.Cell) + 1, 1), size(map.Odds));
M = false(size(map.Odds));
M(sub2ind(size(M), k(:,1), k(:,2))) = true;
end

function out = recode(in, sz)
% Cells (-1 floor, 0 never seen, 1 wall) to bytes or, given their size, bytes back to cells.
% Each cell is one or two yes/no questions: is it floor? If not, is it wall? What followed
% the same five neighbours before says how likely a yes is, and an arithmetic coder spends
% next to nothing on an answer it expected. Both directions ask the same questions in the
% same order, so they always agree on what to expect.
packing = nargin < 2;
if packing, sz = size(in); end
S = zeros(sz + [3 1]);                                 % the cells, with a border of never seen
seen = .5*ones(2, 2, 243);                             % yes or no, question, pattern of the neighbours
low = 0;  high = 2^48 - 1;  n = 0;                     % the answers so far leave this range of numbers
if packing
    S(3:end-1, 2:end) = in;
    out = zeros(1, numel(S));
else
    in = [double(in) zeros(1, 6)];
    value = 256.^(5:-1:0)*in(1:6)';
    next = 7;
end
for c = 2:sz(2)+1
    for r = 3:sz(1)+2
        near = 122 + 81*S(r-1,c) + 27*S(r,c-1) + 9*S(r-1,c-1) + 3*S(r+1,c-1) + S(r-2,c);
        for q = 1:2
            cut = low + floor((high - low)*seen(1,q,near)/(seen(1,q,near) + seen(2,q,near)));
            if packing, yes = S(r,c) == 2*q - 3; else, yes = value <= cut; end
            if yes, high = cut; else, low = cut + 1; end
            seen(2-yes,q,near) = seen(2-yes,q,near) + 1;
            while floor(low/2^40) == floor(high/2^40)  % the first byte is settled
                if packing
                    n = n + 1;
                    out(n) = floor(low/2^40);
                else
                    value = mod(value, 2^40)*256;
                    if next <= numel(in), value = value + in(next); end
                    next = next + 1;
                end
                low = mod(low, 2^40)*256;
                high = mod(high, 2^40)*256 + 255;
            end
            if yes, S(r,c) = 2*q - 3; break, end
        end
    end
end
if packing
    for k = 0:6                                        % the shortest number left in the range
        last = ceil(low/256^(6-k))*256^(6-k);
        if last <= high, break, end
    end
    last = floor(mod(last, 256.^(6:-1:1))./256.^(5:-1:0));
    out = uint8([out(1:n) last(1:k)]);
else
    out = S(3:end-1, 2:end);
end
end
