function sm = lc_seed_mass(port, mode, n, seed_guess_g)
%LC_SEED_MASS  Seed mass and spread, and how well the dispenser counts.
%   sm = lc_seed_mass('COM5')                    by hand: 15 seeds, one at a time
%   sm = lc_seed_mass('COM5', 'hand', 20)
%   sm = lc_seed_mass('COM5', 'servo', 40, 0.35) 40 servo strokes, weighed by the Pico
%   sm = lc_seed_mass('files', 'hand')           again from seed_hand.csv
%   sm = lc_seed_mass('files', 'servo', [], 0.35) again from seed_servo.csv
%
%   Run lc_calibrate first (the Pico must have the right g_per_v, it sends grams).
%
%   'hand':  lay seeds on the hopper one at a time (or drop them into it).
%            Gives the mean mass, the spread (CV) and the weighing noise, and
%            predicts how often a stroke that drops k seeds is counted wrong.
%   'servo': runs `r <n>` on the Pico (n strokes, each weighed) and reads the
%            E lines: seeds per stroke (0/1/2/3...), seed mass from the
%            strokes, and how many strokes were close to a half seed.
%
%   Prints LOADCELL_SEED_MASS_G for loadcell_cal.h and offers to send it.

if nargin < 2 || isempty(mode), mode = 'hand'; end
live = ~strcmpi(port, 'files');
s = [];
if live
    s = serialport(port, 115200);
    cleanup = onCleanup(@() writeline(s, 'x')); %#ok<NASGU>
    writeline(s, 'x');
    pause(0.2);
    flush(s);
end

if strcmpi(mode, 'hand')
    if nargin < 3 || isempty(n), n = 15; end
    sm = by_hand(live, n, s);
else
    if nargin < 3 || isempty(n), n = 40; end
    if nargin < 4, error('servo mode needs a seed mass guess (g), e.g. from hand mode'); end
    sm = by_servo(live, n, seed_guess_g, s);
end

fprintf('\nPaste into loadcell_cal.h:\n#define LOADCELL_SEED_MASS_G      %.4ff\n', sm.mean_g);
save('lc_seed_data.mat', 'sm');
if live
    a = input('Send the seed mass to the Pico now (RAM only)? y/n: ', 's');
    if strncmpi(a, 'y', 1)
        writeline(s, sprintf('m %.4f', sm.mean_g));
    end
end
end

% ============================================================== by hand ====
function sm = by_hand(live, n, s)
settle_s = 0.8;
rec_s = 2.0;
file = 'seed_hand.csv';
if live
    all_lines = {};
    for i = 0:n
        if i == 0
            input(sprintf('\nNo seeds added yet. Hands off, press Enter...'), 's');
        else
            input(sprintf('Seed %d of %d on, hands off, press Enter...', i, n), 's');
        end
        txt = lc_record(s, settle_s + rec_s);
        all_lines = [all_lines; {sprintf('# step %d', i)}; txt]; %#ok<AGROW>
    end
    lc_save(all_lines, file);
end
lines = strtrim(strsplit(fileread(file), {sprintf('\r\n'), sprintf('\n')}));
mark = find(strncmp(lines, '# step', 6));
mark(end + 1) = numel(lines) + 1;
nstep = numel(mark) - 1;
m = zeros(nstep, 1);
sdv = m;
cnt = m;
for i = 1:nstep
    d = lc_read_stream(lines(mark(i) + 1:mark(i + 1) - 1));
    g = d.g(d.t >= d.t(1) + settle_s);
    m(i) = mean(g);
    sdv(i) = std(g);
    cnt(i) = numel(g);
end
steps = diff(m);
noise = median(sdv);
% error of one 0.5 s still-mean difference, as the firmware weighs a stroke
err_g = sqrt(2) * noise / sqrt(25 / 2);

sm.seeds_g = steps;
sm.mean_g = mean(steps);
sm.sd_g = std(steps);
sm.cv = sm.sd_g / sm.mean_g;
sm.noise_g = noise;
sm.weigh_err_g = err_g;

fprintf('\n%d seeds: mean %.4f g, sd %.4f g (CV %.0f %%), min %.4f, max %.4f g\n', ...
        numel(steps), sm.mean_g, sm.sd_g, 100 * sm.cv, min(steps), max(steps));
fprintf('Weighing: %.3f g rms per sample, ~%.3f g per stroke\n', noise, err_g);
if any(steps <= 0)
    fprintf('WARNING: some steps were not positive - a seed missed, or hands touched.\n');
end
fprintf('Predicted chance a stroke is counted wrong, by seeds it drops:\n');
sm.p_wrong = zeros(1, 4);
for k = 1:4
    sd_k = sqrt(k * sm.sd_g ^ 2 + err_g ^ 2) / sm.mean_g;  % in seeds
    sm.p_wrong(k) = erfc(0.5 / sd_k / sqrt(2));
    fprintf('  %d seed%s: %6.2f %%\n', k, iff(k > 1, 's', ' '), 100 * sm.p_wrong(k));
end
if sm.mean_g < 8 * err_g
    fprintf('WARNING: seeds are too light to count reliably by weight on this cell.\n');
end

figure('Name', 'Seed mass (hand)');
histogram_simple(steps, 'seed mass (g)');
end

% ============================================================= by servo ====
function sm = by_servo(live, n, guess, s)
file = 'seed_servo.csv';
if live
    input(sprintf(['\nFill the hopper. The Pico will run %d strokes (r %d),\n' ...
                   'seeds go where they normally would. Press Enter...'], n, n), 's');
    flush(s);
    writeline(s, sprintf('r %d', n));
    txt = lc_record(s, 5 * n + 10, 'J,');
    lc_save(txt, file);
end
d = lc_read_stream(file);
delta = d.ev.delta;
if isempty(delta)
    error('no E lines in %s', file);
end
if ~isempty(d.jobs)
    fprintf('\nJob ended: %s after %d strokes\n', d.jobs{end, 2}, d.jobs{end, 5});
end

% refine the seed mass: m = total mass / total seeds, seeds by rounding
m = guess;
for it = 1:10
    k = round(delta / m);
    if sum(k(k > 0)) == 0, break; end
    m = sum(delta(k > 0)) / sum(k(k > 0));
end
k = round(delta / m);
r = delta / m - k;

sm.mean_g = m;
sm.delta_g = delta;
sm.per_stroke = k;
sm.resid = r;
fprintf('%d strokes, seed mass from strokes %.4f g (guess %.4f g)\n', numel(delta), m, guess);
fprintf('Seeds per stroke:');
for j = min(k):max(k)
    fprintf('  %d: %d', j, sum(k == j));
end
fprintf('\nStrokes near a half seed (|resid| > 0.35): %d (%.0f %%)\n', ...
        sum(abs(r) > 0.35), 100 * mean(abs(r) > 0.35));
fprintf('Spread of single-seed strokes: sd %.4f g (CV %.0f %%)\n', ...
        std(delta(k == 1)), 100 * std(delta(k == 1)) / m);
if mean(k == 1) < 0.6
    fprintf('Tip: fewer than 60 %% of strokes drop exactly one seed - adjust the\n');
    fprintf('     pocket size or the LOAD/DROP angles (test_loadcell o <load_us> <drop_us>).\n');
end

figure('Name', 'Seeds per stroke (servo)');
histogram_simple(delta / m, 'stroke weight loss / seed mass (should cluster on integers)');
end

% ================================================================= util ====
function histogram_simple(x, label)
% plain bar histogram (works without toolboxes and in old releases)
nb = max(10, round(sqrt(numel(x)) * 2));
edges = linspace(min(x) - eps, max(x) + eps, nb + 1);
c = histc(x, edges); %#ok<HISTC>
bar(edges(1:end - 1) + diff(edges) / 2, c(1:end - 1), 1);
grid on; xlabel(label); ylabel('count');
end

function out = iff(c, a, b)
if c, out = a; else, out = b; end
end
