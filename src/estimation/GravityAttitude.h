/**
 * GravityAttitude.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#ifndef ARDUFLITE_ESTIMATION_GRAVITY_ATTITUDE_H
#define ARDUFLITE_ESTIMATION_GRAVITY_ATTITUDE_H

#include <cmath>

#include "src/estimation/ImuState.h"
#include "src/hal/core/Units.h"
#include "src/hal/core/Vec3.h"

namespace arduflite::estimation {

/**
 * @brief The orientation whose roll and pitch put gravity where the
 *        accelerometer sees it, keeping the given yaw.
 *
 * What a fusion filter converges to while the airframe is unaccelerated, in the
 * estimators' convention (Z-Y-X Euler angles, accelerometer reading +1 g on Z
 * when level). Used to re-seed attitude after the inertial sensors were out:
 * the estimate kept integrating stale rates while they were, and converging
 * back from there takes seconds.
 *
 * @param accel_g  body frame
 * @param yaw_deg  yaw to keep: gravity says nothing about heading
 */
inline Quaternion attitudeFromGravity(const Vec3f& accel_g, float yaw_deg)
{
    const float roll  = std::atan2(accel_g.y, accel_g.z);
    const float pitch = std::atan2(-accel_g.x, std::sqrt(accel_g.y * accel_g.y + accel_g.z * accel_g.z));
    const float yaw   = yaw_deg * units::kDegToRad;

    const float cr = std::cos(roll * 0.5f),  sr = std::sin(roll * 0.5f);
    const float cp = std::cos(pitch * 0.5f), sp = std::sin(pitch * 0.5f);
    const float cy = std::cos(yaw * 0.5f),   sy = std::sin(yaw * 0.5f);

    return Quaternion{ cr * cp * cy + sr * sp * sy,
                       sr * cp * cy - cr * sp * sy,
                       cr * sp * cy + sr * cp * sy,
                       cr * cp * sy - sr * sp * cy };
}

} // namespace arduflite::estimation

#endif // ARDUFLITE_ESTIMATION_GRAVITY_ATTITUDE_H
