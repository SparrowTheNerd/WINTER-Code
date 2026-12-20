#pragma once
// Board-to-body axis mapping and low/high range accelerometer selection.
// Shared by the Kalman filter and the flight state machine so both see the same body-frame data.

#include <Eigen/Dense>

constexpr double GRAVITY = 9.80665; // m/s^2
constexpr double ACCEL_TRANSITION = 15.0 * GRAVITY; // switch from ICM42688 (16G) to ADXL375 (200G) at this magnitude (m/s^2)

// map ICM42688 board axes (X up) to body axes (Z up, along the rocket axis)
inline Eigen::Vector3d MapIMU(double input[3]) {
    return Eigen::Vector3d(-input[2], input[1], input[0]);
}

// map ADXL375 axes to body axes (Z up); mounted differently from the ICM42688
inline Eigen::Vector3d MapHighG(float input[3]) {
    return Eigen::Vector3d(-input[2], -input[1], -input[0]);
}

/**
 * @brief  Body-frame specific force from whichever accelerometer is in range
 * @param  icm: ICM42688 accel_ms2 (board axes)
 * @param  adxl: ADXL375 accel_ms2 (board axes)
 * @param  highGActive: set true when the ADXL375 reading is returned
 * @retval Specific force in body axes (m/s^2); reads +1G along Z when sitting upright on the pad
 */
inline Eigen::Vector3d SelectBodyAccel(double icm[3], float adxl[3], bool* highGActive) {
    Eigen::Vector3d a = MapIMU(icm);
    *highGActive = (a.norm() >= ACCEL_TRANSITION);
    if (*highGActive) {
        a = MapHighG(adxl);
    }
    return a;
}
