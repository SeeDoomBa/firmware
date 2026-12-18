function d = lc_read_stream(src)
%LC_READ_STREAM  Parse test_loadcell output.
%   d = lc_read_stream('file.csv')   from a saved recording
%   d = lc_read_stream(lines)        from a cell array of lines (lc_record)
%
%   L,seq,t_ms,raw,volts,grams,stable,state,servo_us   -> d.seq d.t d.raw d.v d.g
%                                                        d.stable d.state d.servo_us
%   E,job,stroke,w0,w1,delta_g,n,resid,seed_g,counted,target -> d.ev (struct of columns)
%   J,job,result,target,counted,strokes,ambiguous,seed_g     -> d.jobs (cell rows)
%   Lines starting with # are comments. d.gaps = samples missing (seq jumps).

if ischar(src) && exist(src, 'file') == 2
    txt = strsplit(fileread(src), {sprintf('\r\n'), sprintf('\n')});
elseif ischar(src) || isa(src, 'string')
    txt = cellstr(src);
else
    txt = src;
end
txt = strtrim(txt(:));

M = parse_num(txt(strncmp(txt, 'L,', 2)), 8);
d.seq      = M(:, 1);
d.t        = M(:, 2) / 1000;          % s
d.raw      = M(:, 3);
d.v        = M(:, 4);                 % INA125 output, V
d.g        = M(:, 5);                 % net grams with the Pico's current calibration
d.stable   = M(:, 6) == 1;
d.state    = M(:, 7);
d.servo_us = M(:, 8);
d.gaps     = sum(max(diff(d.seq) - 1, 0));

E = parse_num(txt(strncmp(txt, 'E,', 2)), 10);
names = {'job', 'stroke', 'w0', 'w1', 'delta', 'n', 'resid', 'seed', 'counted', 'target'};
for k = 1:numel(names)
    d.ev.(names{k}) = E(:, k);
end

J = txt(strncmp(txt, 'J,', 2));
d.jobs = cell(numel(J), 7);
for i = 1:numel(J)
    p = strsplit(J{i}, ',');
    if numel(p) == 8
        d.jobs(i, :) = {str2double(p{2}), p{3}, str2double(p{4}), str2double(p{5}), ...
                        str2double(p{6}), str2double(p{7}), str2double(p{8})};
    end
end
end

function M = parse_num(lines, n)
M = zeros(numel(lines), n);
k = 0;
for i = 1:numel(lines)
    p = str2double(strsplit(lines{i}(3:end), ','));
    if numel(p) == n && all(~isnan(p))
        k = k + 1;
        M(k, :) = p;
    end
end
M = M(1:k, :);
end
