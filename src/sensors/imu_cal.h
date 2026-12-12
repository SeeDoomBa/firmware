#pragma once
// Fixed IMU calibration constants.

// ---- Accelerometer (paste the imu_calibrate.m output here) ----------------
// corrected = (raw_si - offset) / scale, per axis, sensor frame.
#define IMU_CAL_ACCEL_OFFSET_X 0.0505f
#define IMU_CAL_ACCEL_OFFSET_Y -0.3640f
#define IMU_CAL_ACCEL_OFFSET_Z 0.0535f
#define IMU_CAL_ACCEL_SCALE_X 1.00382f
#define IMU_CAL_ACCEL_SCALE_Y 1.00191f
#define IMU_CAL_ACCEL_SCALE_Z 0.99422f

// ---- Mounting: sensor axes -> robot axes ------------------------------------
// Robot axes: x forward, y left, z up.  robot = M * sensor.
// Board flat, components up, silkscreen X arrow pointing forward: identity.
// Upside down (flipped about X): { 1,0,0,  0,-1,0,  0,0,-1 }.
// Check: robot level and still -> accel z = +9.81; turning left -> gyro z > 0.
#define IMU_CAL_MOUNT {1, 0, 0, 0, 1, 0, 0, 0, 1}

// Gyro bias is NOT here: it changes every power-up, so the fusion task
// measures it at startup and on fusion_request_calibration().