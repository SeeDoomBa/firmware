function k = imu_scales(accel_fs_g, gyro_fs_dps)
%IMU_SCALES  Count -> SI factors for the LSM6DS3TR-C (same tables as imu.c).
%   k = imu_scales(4, 500)  -> k.acc (m/s^2 per count), k.gyro (rad/s per count)

if nargin < 1, accel_fs_g  = 4;   end
if nargin < 2, gyro_fs_dps = 500; end

g = 9.80665;
acc_mg  = containers.Map([2 4 8 16],              [0.061 0.122 0.244 0.488]);
gyr_mdps = containers.Map([125 250 500 1000 2000], [4.375 8.75 17.5 35 70]);

k.g    = g;
k.acc  = acc_mg(accel_fs_g)   * 1e-3 * g;
k.gyro = gyr_mdps(gyro_fs_dps) * 1e-3 * pi / 180;
end
