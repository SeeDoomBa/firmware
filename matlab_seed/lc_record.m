function lines = lc_record(s, seconds, until_prefix)
%LC_RECORD  Stream from test_loadcell for a while and return the lines.
%   lines = lc_record(s, seconds)               s = serialport object
%   lines = lc_record(s, seconds, 'J,')         stop early when a J line arrives
%   Sends 's' (stream on) first and 'x' (stream off) at the end.

if nargin < 3, until_prefix = ''; end
flush(s);
writeline(s, 's');
lines = cell(0, 1);
t0 = tic;
while toc(t0) < seconds
    if s.NumBytesAvailable > 0
        l = strtrim(char(readline(s)));
        lines{end + 1, 1} = l; %#ok<AGROW>
        if ~isempty(until_prefix) && strncmp(l, until_prefix, numel(until_prefix))
            break;
        end
    else
        pause(0.01);
    end
end
writeline(s, 'x');
pause(0.1);
flush(s);
end
