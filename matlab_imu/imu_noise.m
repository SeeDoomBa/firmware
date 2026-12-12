function out = imu_noise(filename)
%IMU_NOISE  Allan deviation of a long still recording (no toolboxes needed).
%   out = imu_noise("still_30min.csv")
%   Plots Allan deviation for gyro and accel and reads off the numbers the
%   EKF needs:
%     N  : white noise (angle / velocity random walk), at tau = 1 s
%     B  : bias instability, the flat bottom of the curve (min / 0.664)

k = imu_scales(4, 500);
d = imu_read_stream(filename, k);
fs = 1 / median(d.dt(d.dt > 0));
fprintf("%d samples, %.1f min, fs %.1f Hz, gaps %d, temp %.1f..%.1f C\n", ...
        numel(d.seq), numel(d.seq) / fs / 60, fs, d.gaps, min(d.temp), max(d.temp));

[tau, ag] = adev(d.gyro, fs);
[~,   aa] = adev(d.acc,  fs);

lbl = ["x" "y" "z"];
figure("Name", "IMU Allan deviation");
subplot(1, 2, 1); loglog(tau, ag); grid on;
xlabel("\tau (s)"); ylabel("rad/s"); title("Gyro"); legend(lbl);
subplot(1, 2, 2); loglog(tau, aa); grid on;
xlabel("\tau (s)"); ylabel("m/s^2"); title("Accel"); legend(lbl);

[~, i1] = min(abs(tau - 1));
out.gyro_N = ag(i1, :);             % rad/s/sqrt(Hz)
out.acc_N  = aa(i1, :);             % m/s^2/sqrt(Hz)
out.gyro_B = min(ag) / 0.664;       % rad/s
out.acc_B  = min(aa) / 0.664;       % m/s^2

fprintf("\nGyro  N (ARW) : %.2e %.2e %.2e rad/s/sqrt(Hz)\n", out.gyro_N);
fprintf("Gyro  B       : %.2e %.2e %.2e rad/s\n",            out.gyro_B);
fprintf("Accel N (VRW) : %.2e %.2e %.2e m/s^2/sqrt(Hz)\n",  out.acc_N);
fprintf("Accel B       : %.2e %.2e %.2e m/s^2\n",            out.acc_B);
end

function [tau, ad] = adev(x, fs)
% Overlapping Allan deviation, log-spaced cluster sizes.
N  = size(x, 1);
m  = unique(round(logspace(0, log10(floor(N / 3)), 60)))';
th = cumsum(x, 1) / fs;             % integrated signal
ad = zeros(numel(m), size(x, 2));
for i = 1:numel(m)
    mi = m(i);
    t  = mi / fs;
    dd = th(1 + 2*mi:N, :) - 2 * th(1 + mi:N - mi, :) + th(1:N - 2*mi, :);
    ad(i, :) = sqrt(sum(dd.^2, 1) / (2 * t^2 * (N - 2*mi)));
end
tau = m / fs;
end
