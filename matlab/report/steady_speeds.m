function [w, info] = steady_speeds(file, startTag)
%STEADY_SPEEDS  Steady speed of every run in a DAQ v2.x log.
%   A run starts at a '# FORWARD' (or startTag) comment and ends at '# STOPPED'.
%   Within a run, I2C LOST/BACK markers split the data (counts are re-synced
%   across them). Each piece longer than 0.6 s, minus the first 0.6 s of
%   spin-up, is fitted with a straight line counts(t); the run's speed is the
%   duration-weighted mean slope.  w: [nRuns x 1] rad/s (magnitude).
if nargin < 2, startTag = 'FORWARD'; end
L = read_log_(file);
isStart = contains(L.c, ['# ' startTag]);
isStop  = contains(L.c, '# STOPPED');
isBreak = contains(L.c, 'I2C LOST') | contains(L.c, 'I2C BACK');
w = []; info = struct('dur', {}, 'n', {});
starts = find(isStart);
for s = starts.'
    e = find(isStop & (1:numel(L.c)).' > s, 1);
    if isempty(e), r1 = size(L.d,1); else, r1 = L.ci(e); end
    r0 = L.ci(s) + 1;
    br = L.ci(isBreak & (1:numel(L.c)).' > s & (1:numel(L.c)).' < max(e, s));
    edges = unique([r0; br(:)+1; r1+1]);
    num = 0; den = 0; t0run = L.d(r0, 2);
    for k = 1:numel(edges)-1
        rows = edges(k):edges(k+1)-1;
        if numel(rows) < 10, continue; end
        t = (L.d(rows,2) - t0run)/1000;
        keep = t > 0.6 & t < (t(end) - 0.1);
        if sum(keep) < 30, continue; end
        pf = polyfit(t(keep), L.d(rows(keep),4), 1);
        dur = t(find(keep, 1, 'last')) - t(find(keep, 1));
        num = num + abs(pf(1))*dur; den = den + dur;
    end
    if den > 0
        w(end+1, 1) = num/den * 2*pi/4096; %#ok<AGROW>
        info(end+1) = struct('dur', den, 'n', numel(edges)-1); %#ok<AGROW>
    end
end
end

function L = read_log_(f)
lines = splitlines(fileread(f));
nc = cellfun(@(s) sum(s == ','), lines);
isd = ~cellfun(@isempty, regexp(lines, '^-?\d+,', 'once')) & (nc == 5 | nc == 8);
ncol = nc(find(isd, 1)) + 1;
isd = isd & nc == ncol - 1;
L.d = reshape(sscanf(strjoin(lines(isd), ','), '%f,'), ncol, []).';
isc = startsWith(lines, '#');
L.c = lines(isc);
cum = cumsum(isd);
L.ci = cum(isc);
end
