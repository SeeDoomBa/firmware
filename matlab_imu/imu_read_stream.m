function d = imu_read_stream(src, k)
%IMU_READ_STREAM  Parse imu_stream CSV text into SI units.
%   d = imu_read_stream(text_or_filename, k)
%   k: struct from imu_scales().
%   d.seq, d.gyro (rad/s, Nx3), d.acc (m/s^2, Nx3), d.gyro_raw, d.acc_raw,
%   d.temp (C), d.dt (s), d.gaps (missing samples, from seq).

if isfile(src)
    txt = fileread(src);
else
    txt = src;
end

lines = splitlines(string(txt));
lines = lines(~startsWith(lines, "#") & count(lines, ",") == 8);   % whole data lines only
if isempty(lines)
    error("imu_read_stream: no data lines found");
end
M = str2double(split(lines, ","));          % N x 9 (9 x 1 for a single line)
M = reshape(M, [], 9);
M = M(all(~isnan(M), 2), :);
if isempty(M)
    error("imu_read_stream: no data lines found");
end

d.seq      = M(:, 1);
d.gyro_raw = M(:, 2:4);
d.acc_raw  = M(:, 5:7);
d.temp     = M(:, 8);
d.dt       = M(:, 9) * 1e-6;
d.gyro     = d.gyro_raw * k.gyro;
d.acc      = d.acc_raw  * k.acc;
d.gaps     = sum(max(diff(d.seq) - 1, 0));
end
