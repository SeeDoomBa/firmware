function cal = imu_calibrate(port, seconds)
%IMU_CALIBRATE  Six-position accelerometer calibration for the LSM6DS3TR-C.
%
%   cal = imu_calibrate("COM5")        live: prompts for each position,
%                                      records over the serial port
%   cal = imu_calibrate("COM5", 8)     same, 8 s per position (default 5)
%   cal = imu_calibrate("files")       offline: uses x_up.csv, x_dn.csv,
%                                      y_up.csv, ... in the current folder
%
%   Needs the imu_stream firmware on the Pico (live mode).
%   Prints the #define lines for imu_cal.h and saves imu_cal_data.mat.

if nargin < 2, seconds = 5; end
k = imu_scales(4, 500);                 % must match IMU_ACCEL_FS_G / IMU_GYRO_FS_DPS

axes_ = ["x" "y" "z"];
dirs  = ["up" "dn"];
gyro_still_max = 15;                    % counts std (~0.26 deg/s at +-500 dps)

live = ~strcmpi(port, "files");
if live
    s = serialport(port, 115200);       % baud is ignored over USB
    cleanup = onCleanup(@() stop_stream(s)); %#ok<NASGU>
    stop_stream(s);
end

data = struct();
for i = 1:3
    for j = 1:2
        name = axes_(i) + "_" + dirs(j);
        while true
            if live
                arrow = ["+" "-"];
                input(sprintf("\nPlace the board with %s pointing %s (%s%s axis up), " + ...
                      "hold still, press Enter...", upper(axes_(i)), ...
                      ifelse(j == 1, "UP", "DOWN"), arrow(j), upper(axes_(i))), "s");
                txt = record(s, seconds);
                writelines(txt, name + ".csv");          % keep the raw data
                try
                    d = imu_read_stream(txt, k);
                catch
                    fprintf("%-5s no data received (is imu_stream running?) -> redo\n", name);
                    continue
                end
            else
                d = imu_read_stream(name + ".csv", k);
            end

            [ok, msg] = check_position(d, i, j, k, gyro_still_max);
            fprintf("%-5s %5d samples, gaps %d, |a| %.3f m/s^2 %s\n", ...
                    name, numel(d.seq), d.gaps, mean(vecnorm(d.acc, 2, 2)), msg);
            if ok || ~live, break; end
            fprintf("      -> redo this position\n");
        end
        data.(name) = d;
    end
end

% ---- Offset and scale per axis --------------------------------------------
offset = zeros(1, 3);
scale  = zeros(1, 3);
for i = 1:3
    up = mean(data.(axes_(i) + "_up").acc(:, i));
    dn = mean(data.(axes_(i) + "_dn").acc(:, i));
    offset(i) = (up + dn) / 2;
    scale(i)  = (up - dn) / (2 * k.g);
end

% ---- Check: corrected |a| in all six positions should be ~g -----------------
fprintf("\nCorrected |a| per position (should all be %.3f):\n", k.g);
for f = string(fieldnames(data))'
    a = (data.(f).acc - offset) ./ scale;
    raw = mean(vecnorm(data.(f).acc, 2, 2));
    cor = mean(vecnorm(a, 2, 2));
    fprintf("  %-5s before %.3f  after %.3f\n", f, raw, cor);
end

% ---- Gyro: bias and noise (information only; firmware measures bias itself) ----
G = [];
for f = string(fieldnames(data))'
    G = [G; data.(f).gyro - mean(data.(f).gyro)]; %#ok<AGROW>
end
allg = cell2mat(cellfun(@(f) mean(data.(f).gyro), fieldnames(data), "UniformOutput", false));
fprintf("\nGyro bias (mean over positions): % .4f % .4f % .4f rad/s\n", mean(allg));
fprintf("Gyro bias spread between positions: %.4f %.4f %.4f rad/s\n", std(allg));
fprintf("Gyro noise (std per sample):        %.4f %.4f %.4f rad/s\n", std(G));

% ---- Output ---------------------------------------------------------------
fprintf("\n// ---- paste into imu_cal.h ----\n");
for i = 1:3
    fprintf("#define IMU_CAL_ACCEL_OFFSET_%s  %.4ff\n", upper(axes_(i)), offset(i));
end
for i = 1:3
    fprintf("#define IMU_CAL_ACCEL_SCALE_%s   %.5ff\n", upper(axes_(i)), scale(i));
end

cal.offset = offset;
cal.scale  = scale;
cal.data   = data;
save("imu_cal_data.mat", "cal");
fprintf("\nSaved imu_cal_data.mat\n");
end

% ============================================================================
function txt = record(s, seconds)
flush(s);
write(s, 's', "char");
pause(seconds);
write(s, 'x', "char");
pause(0.3);
txt = "";
while s.NumBytesAvailable > 0
    txt = txt + string(char(read(s, s.NumBytesAvailable, "uint8")));
    pause(0.05);
end
end

function stop_stream(s)
write(s, 'x', "char");
pause(0.2);
flush(s);
end

function [ok, msg] = check_position(d, i, j, k, gyro_still_max)
ok = true; msg = "OK";
gstd = max(std(d.gyro_raw));
sgn  = 3 - 2 * j;                                   % +1 up, -1 down
a    = mean(d.acc);
if numel(d.seq) < 200
    ok = false; msg = "too few samples (is imu_stream running?)";
elseif gstd > gyro_still_max
    ok = false; msg = string(sprintf("MOVED (gyro std %.0f counts)", gstd));
elseif sgn * a(i) < 0.9 * k.g
    ok = false; msg = string(sprintf("WRONG ORIENTATION (a = %.2f %.2f %.2f)", a));
elseif max(abs(a(setdiff(1:3, i)))) > 0.15 * k.g
    msg = string(sprintf("OK, but tilted ~%.0f deg", ...
          asind(max(abs(a(setdiff(1:3, i)))) / k.g)));
end
if d.gaps > 0
    msg = msg + sprintf(" (%d samples lost)", d.gaps);
end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
