function cal = lc_calibrate(port, masses_g, seconds)
%LC_CALIBRATE  Zero + span calibration of the seed hopper load cell.
%   cal = lc_calibrate('COM5', [50 100 200])    live, test_loadcell on the Pico
%   cal = lc_calibrate('files', [50 100 200])   again from cal_0g.csv, cal_50g.csv, ...
%
%   Step 0: everything that always sits on the cell (empty hopper, dispenser)
%   and nothing else. Then each total of reference masses in masses_g, laid
%   on the hopper where seeds would be. Weigh the reference masses on a
%   kitchen scale first (coins, nuts, water in a bag).
%   Keep the heaviest step near the most the hopper will ever hold.
%
%   Board as drawn (LOADCELL_WIRING 0: 1.24 V excitation, IAREF on GND): the
%   output starts near 0 V and is only usable above 0.2 V, so the empty
%   hopper must already lift it there (zero step is refused otherwise).
%
%   Fits volts = zero_v + grams / g_per_v (least squares), checks linearity
%   and noise, prints the #define lines for loadcell_cal.h, saves
%   lc_cal_data.mat, and offers to send the result to the Pico (RAM only).
%   No toolboxes. Needs lc_read_stream.m, lc_record.m, lc_save.m.

if nargin < 2 || isempty(masses_g), masses_g = [50 100 200]; end
if nargin < 3, seconds = 4; end
pts = [0, masses_g(:).'];
skip_s = 1.0;                          % ignore the first second (hands, bounce)

live = ~strcmpi(port, 'files');
if live
    s = serialport(port, 115200);      % baud is ignored over USB
    cleanup = onCleanup(@() writeline(s, 'x')); %#ok<NASGU>
    writeline(s, 'x');
    pause(0.2);
    flush(s);
end

V = zeros(size(pts));
Vsd = V;
N = V;
for i = 1:numel(pts)
    name = sprintf('cal_%gg', pts(i));
    while true
        if live
            if pts(i) == 0
                input(sprintf(['\nZERO: only what always sits on the cell (empty hopper,\n' ...
                    'dispenser). Hands off, press Enter...']), 's');
            else
                input(sprintf('\n%g g of reference masses on in total. Hands off, press Enter...', ...
                    pts(i)), 's');
            end
            txt = lc_record(s, seconds + skip_s);
            lc_save(txt, [name '.csv']);
            d = lc_read_stream(txt);
        else
            d = lc_read_stream([name '.csv']);
        end
        [ok, msg, v] = check_step(d, skip_s);
        fprintf('%-10s %4d samples, gaps %d, %.5f V, sd %.1f uV %s\n', name, numel(v), ...
                d.gaps, mean(v), 1e6 * std(v), msg);
        if ok || ~live, break; end
        fprintf('           -> redo this step\n');
    end
    V(i) = mean(v);
    Vsd(i) = std(v);
    N(i) = numel(v);
end

% ---- Fit --------------------------------------------------------------------
p = polyfit(pts, V, 1);                % V = p(1) * grams + p(2)
g_per_v = 1 / p(1);
zero_v = p(2);
resid_g = (V - polyval(p, pts)) * g_per_v;
noise_g = median(Vsd) * abs(g_per_v);  % one 50 Hz sample
span = max(pts);

fprintf('\nFit: %.4f V at 0 g, %.3f mV/g (%.2f g/V)\n', zero_v, 1e3 * p(1), g_per_v);
fprintf('Residuals (g):');
fprintf(' %+.3f', resid_g);
fprintf('\nNon-linearity %.3f %% of %g g\n', 100 * max(abs(resid_g)) / span, span);
fprintf('Noise %.3f g rms per sample -> 0.5 s mean %.3f g\n', noise_g, noise_g / sqrt(25 / 2));
fprintf('Resolution: %.3f g per ADS step at +-4.096 V, %.3f g at +-1.024 V\n', ...
        abs(g_per_v) * 4.096 / 32768, abs(g_per_v) * 1.024 / 32768);

if V(1) < 1.0
    fprintf(['\nIAREF on GND (board as drawn): use LOADCELL_WIRING 0.\n' ...
             'Empty hopper reads %.3f V (%.0f g of headroom above the 0.20 V limit).\n'], ...
            V(1), (V(1) - 0.20) * abs(g_per_v));
    if g_per_v < 0
        fprintf(['WARNING: the output FALLS as weight is added; with IAREF on GND it will\n' ...
                 '         hit the rail. Swap S+ and S- (or turn the cell over).\n']);
    end
    if abs(p(1)) < 0.25e-3
        fprintf(['WARNING: only %.3f mV/g (expect ~0.7 mV/g for a 500 g 0.7 mV/V cell at\n' ...
                 '         1.24 V). The bridge signal sits at ~0.62 V, under the INA125''s 1 V\n' ...
                 '         minimum input; this is probably that. Fix: VREFOUT to VREF2.5.\n'], 1e3 * abs(p(1)));
    end
end
vmax = max(V);
if vmax > 3.5
    fprintf('WARNING: %.2f V at %g g is above LOADCELL_V_MAX (3.5 V).\n', vmax, span);
end
if max(abs(resid_g)) > 0.005 * span + 0.2
    fprintf(['WARNING: points off the line - something touched the cell, a mass was wrong,\n' ...
             '         or (IAREF on GND) the INA125 inputs are below their 1 V minimum.\n']);
end

% Still-detection thresholds for the firmware (0.5 s window of 25 samples).
% sd of 25 samples ~ noise +-15 %, half-window drift ~ 0.41 * noise.
sd_max = max(2.0 * noise_g, 0.02);
drift_max = max(1.6 * noise_g, 0.02);

fprintf('\nPaste into loadcell_cal.h:\n');
fprintf('#define LOADCELL_CAL_ZERO_V       %.4ff\n', zero_v);
fprintf('#define LOADCELL_CAL_G_PER_V      %.2ff\n', g_per_v);
fprintf('#define LOADCELL_STABLE_SD_G      %.3ff\n', sd_max);
fprintf('#define LOADCELL_STABLE_DRIFT_G   %.3ff\n', drift_max);

cal = struct('zero_v', zero_v, 'g_per_v', g_per_v, 'noise_g', noise_g, ...
             'sd_max_g', sd_max, 'drift_max_g', drift_max, 'pts_g', pts, 'v', V, ...
             'v_sd', Vsd, 'n', N, 'resid_g', resid_g);
save('lc_cal_data.mat', 'cal');

figure('Name', 'Load cell calibration');
subplot(2, 1, 1);
plot(pts, V, 'o', pts, polyval(p, pts), '-');
grid on; xlabel('mass (g)'); ylabel('INA125 output (V)');
title(sprintf('%.3f mV/g, zero %.4f V', 1e3 * p(1), zero_v));
subplot(2, 1, 2);
stem(pts, resid_g);
grid on; xlabel('mass (g)'); ylabel('residual (g)');

if live
    a = input('\nSend this calibration to the Pico now (RAM only)? y/n: ', 's');
    if strncmpi(a, 'y', 1)
        writeline(s, sprintf('c %.5f %.3f', zero_v, g_per_v));
        pause(0.1);
        writeline(s, sprintf('b %.3f %.3f', sd_max, drift_max));
        fprintf('Sent. It is lost at reset: paste the #defines to keep it.\n');
    end
end
end

function [ok, msg, v] = check_step(d, skip_s)
ok = false;
v = [];
if numel(d.v) < 25
    msg = '<- nothing received (is test_loadcell running, serial monitor closed?)';
    return;
end
keep = d.t >= d.t(1) + skip_s;
v = d.v(keep);
r = d.raw(keep);
if any(r >= 32760)
    msg = '<- ADS saturated (too heavy, or wrong LOADCELL_FSR)';
    return;
end
if any(v < 0.20)
    msg = ['<- output below 0.20 V: INA125 at its bottom rail. With IAREF on GND the' ...
           ' empty hopper must load the cell more (add a fixed weight) or swap S+/S-'];
    return;
end
h = floor(numel(v) / 2);
step = abs(mean(v(end - h + 1:end)) - mean(v(1:h)));
if step > 6 * std(v) / sqrt(h / 3) && step > 30e-6
    msg = sprintf('<- moving (%.0f uV change during the recording)', 1e6 * step);
    return;
end
ok = true;
msg = '';
end
