function M = qrEncode(text, rank)
% QRENCODE  Turn text into a QR code; true is a black square.
%   MATLAB can read QR codes but has no function to make them, so this is a
%   small one. Any plain text will do, but 0-9, A-Z, space and $%*+-./: take the
%   least room (5.5 bits each) if nothing else follows them: https://example.com/#LIKE-THIS
%   Picks the smallest code that fits (but never one of 101 squares, see room(21) below), at the lowest error-correction level.
%   The standard has eight patterns to break up large plain areas, and a score
%   for how hard the result is to read. rank 1 gives the easiest of the eight,
%   rank 8 the hardest; all carry the same text.
%   The number tables are those of the QR code standard, ISO/IEC 18004. The formulas for the
%   room in a code and for its alignment squares are the ones open QR libraries use, such as
%   https://www.nayuki.io/page/qr-code-generator-library
arguments
    text
    rank (1,1) double {mustBeInteger, mustBeInRange(rank, 1, 8)} = 1
end
text = char(text);
assert(all(text < 128), 'qrEncode:alphabet', 'Only plain text without accents can go into the code.');
[known, v] = ismember(text, '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:');
front = double(text(1:max([0 find(~known)])));        % up to the last other character, 8 bits each
v = v(numel(front)+1:end) - 1;
n = numel(v);

% Smallest version whose data space fits the text
parity = [7 10 15 20 26 18 20 24 30 18 20 24 26 30 22 24 28 30 28 28 28 28 30 30 26 28 30 30 30 30 30 30 30 30 30 30 30 30 30 30];
blocks = [1 1 1 1 1 2 2 2 2 4 4 4 4 4 6 6 6 6 7 8 8 9 9 10 12 12 12 13 14 15 16 17 18 19 19 20 21 22 24 25];
ver = 1:40;
nAlign = (ver > 1).*(floor(ver/7) + 2);
total = floor(((16*ver + 128).*ver + 64 - (ver > 1).*((25*nAlign - 10).*nAlign - 55) - 36*(ver > 6))/8);
room = total - parity.*blocks;                        % data bytes in each version
room(21) = 0;                                         % not this one: readers built on OpenCV look for 7 of its 22 small squares in the wrong place
lenBits = 9 + 2*(ver > 9) + 2*(ver > 26);
frontBits = 8 + 8*(ver > 9);
ver = find((n > 0)*(4 + lenBits + ceil(5.5*n)) + ~isempty(front)*(4 + frontBits + 8*numel(front)) <= 8*room, 1);
assert(~isempty(ver), 'qrEncode:tooLong', '%d characters do not fit in one QR code.', numel(text));

% Text to bytes: the front, then two characters in 11 bits, then the standard padding
bits = [];
if ~isempty(front), bits = [0 1 0 0, toBits(numel(front), frontBits(ver)), toBits(front, 8)]; end
even = 2*floor(n/2);
if n > 0, bits = [bits, 0 0 1 0, toBits(n, lenBits(ver)), toBits(45*v(1:2:even) + v(2:2:even), 11)]; end
if even < n, bits = [bits toBits(v(n), 6)]; end
bits = [bits zeros(1, min(4, 8*room(ver) - numel(bits)))];
bits = [bits zeros(1, mod(-numel(bits), 8))];
data = 2.^(7:-1:0)*reshape(bits, 8, []);
pad = repmat([236 17], 1, room(ver));
data = [data pad(1:room(ver) - numel(data))];

% Split into blocks (short ones first), add error correction, interleave
nb = blocks(ver);
short = floor(room(ver)/nb);
sizes = short + ((1:nb) > nb - mod(room(ver), nb));
D = nan(nb, short + 1);
E = zeros(nb, parity(ver));
stop = cumsum(sizes);
for k = 1:nb
    chunk = data(stop(k)-sizes(k)+1:stop(k));
    D(k,1:sizes(k)) = chunk;
    E(k,:) = reedSolomon(chunk, parity(ver));
end
D = D(:);
bytes = [D(~isnan(D)); E(:)]';
bits = toBits(bytes, 8);

% Fixed patterns; F marks squares that cannot carry data
N = 17 + 4*ver;
M = false(N);
F = false(N);
M(7,:) = mod(1:N, 2);   M(:,7) = mod(1:N, 2);         % timing lines
F(7,:) = true;          F(:,7) = true;
ring = @(r) max(abs((-r:r)'), abs(-r:r));
finder = ring(4) ~= 2 & ring(4) ~= 4;
for c = [4 4; 4 N-3; N-3 4]'                          % the three big corner squares
    r = c(1) + (-4:4);  q = c(2) + (-4:4);
    in = r >= 1 & r <= N;  iq = q >= 1 & q <= N;
    M(r(in), q(iq)) = finder(in, iq);
    F(r(in), q(iq)) = true;
end
if ver > 1                                            % the small alignment squares
    gap = 2*ceil((4*ver + 4)/(2*nAlign(ver) - 2));
    if ver == 32, gap = 26; end
    at = [7, N - 6 - gap*(nAlign(ver)-2:-1:0)];
    for r = at
        for q = at
            if (r == 7 && (q == 7 || q == at(end))) || (r == at(end) && q == 7), continue, end
            M(r+(-2:2), q+(-2:2)) = ring(2) ~= 1;
            F(r+(-2:2), q+(-2:2)) = true;
        end
    end
end
M(N-7, 9) = true;
F([1:9 N-7:N], 9) = true;          F(9, [1:9 N-7:N]) = true;
if ver > 6
    f = logical(bitget(appendCheck(ver, 12, 7973), 1:18));
    M(1:6, N-10:N-8) = reshape(f, 3, 6)';
    M(N-10:N-8, 1:6) = reshape(f, 3, 6);
    F(1:6, N-10:N-8) = true;       F(N-10:N-8, 1:6) = true;
end

% Data runs up and down in two-wide columns
plain = false(N);
k = 0;
up = true;
for right = [N:-2:9 6:-2:2]
    rows = 1:N;
    if up, rows = N:-1:1; end
    for r = rows
        for q = [right right-1]
            if F(r,q), continue, end
            k = k + 1;
            plain(r,q) = k <= numel(bits) && bits(k);
        end
    end
    up = ~up;
end

% Flip the data by each of the eight patterns, and take the one asked for
[c, r] = meshgrid(0:N-1);
both = mod(r.*c, 2) + mod(r.*c, 3);
patterns = {mod(r+c,2), mod(r,2), mod(c,3), mod(r+c,3), mod(floor(r/2) + floor(c/3), 2), ...
    both, mod(both,2), mod(mod(r+c,2) + mod(r.*c,3), 2)};
codes = cell(1, 8);
for k = 1:8
    f = bitxor(appendCheck(7 + k, 10, 1335), 21522);  % format: level L and the pattern
    f = logical(bitget(f, 1:15));
    M([1:6 8 9], 9) = f(1:8);      M(9, [8 6:-1:1]) = f(9:15);
    M(9, N:-1:N-7) = f(1:8);       M(N-6:N, 9) = f(9:15);
    codes{k} = M | (xor(plain, patterns{k} == 0) & ~F);
end
[~, order] = sort(cellfun(@hardToRead, codes));
M = codes{order(rank)};
end

function score = hardToRead(M)
% The standard's score: long runs of one colour, plain 2-by-2 blocks, copies of the big corner squares, and too much of one colour.
b = conv2(double(M), ones(2), 'valid');
score = 3*nnz(b == 0 | b == 4) + 10*floor(20*abs(mean(M, 'all') - .5));
corner = [1 0 1 1 1 0 1];
for A = {double(M), double(M')}
    for line = A{1}
        run = diff([0; find(diff(line)); numel(line)]);
        score = score + sum(run(run > 4) - 2) + 40*(numel(strfind(line', [corner 0 0 0 0])) + numel(strfind(line', [0 0 0 0 corner])));
    end
end
end

function b = toBits(v, n)
% Each number as n bits, most significant first, in one row.
b = reshape(bitget(repmat(uint32(v(:)'), n, 1), repmat((n:-1:1)', 1, numel(v))), 1, []);
b = double(b);
end

function v = appendCheck(v, n, poly)
% v followed by its n-bit BCH check digits.
r = v;
for k = 1:n
    r = bitshift(r, 1);
    if bitget(r, n + 1), r = bitxor(r, poly); end
end
v = bitshift(v, n) + r;
end

function e = reedSolomon(data, n)
% n error-correction bytes, by long division in the QR code's byte arithmetic.
persistent EXP LOG
if isempty(EXP)
    EXP = zeros(1, 510);
    x = 1;
    for k = 1:255
        EXP([k k+255]) = x;
        LOG(x) = k - 1;
        x = 2*x;
        if x > 255, x = bitxor(x, 285); end
    end
end
g = 1;                                                % generator (x-1)(x-2)(x-4)...
for k = 0:n-1
    shifted = zeros(1, numel(g));
    shifted(g > 0) = EXP(LOG(g(g > 0)) + k + 1);
    g = bitxor([g 0], [0 shifted]);
end
e = zeros(1, n);
for d = data
    lead = bitxor(d, e(1));
    e = [e(2:end) 0];
    if lead > 0, e = bitxor(e, EXP(LOG(lead) + LOG(g(2:end)) + 1)); end
end
end
