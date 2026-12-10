/**
 * PreflightCheck.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 01 February 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 *
 * @file PreflightCheck.cpp
 * @brief Implementation of preflight validation system.
 */

#include "src/utils/PreflightCheck.h"
#include "src/core/FlightTypes.h"
#include "src/estimation/InertialSubsystem.h"
#include "src/state/StateManagement.h"
#include "src/controller/ArduFliteController.h"
#include "src/hal/device/RcLink.h"
#include "src/utils/Logging.h"
#include "src/utils/ConfigRegistry.h"
#include "include/ConfigKeys.h"

#include <math.h>

namespace PreflightCheck
{

PreflightResult runAllChecks(
    arduflite::estimation::InertialSubsystem* imu,
    ArduFliteController* controller,
    arduflite::device::RcLink* rcLink,
    ArmContext context)
{
    PreflightResult result;
    result.inflightRearm = (context == ArmContext::INFLIGHT_REARM);

    if (result.inflightRearm)
    {
        LOG_WARN("=== Running Preflight Checks (INFLIGHT RE-ARM — reduced suite) ===");

        // Only checks safe to run on a moving, airborne aircraft. MANUAL is
        // what the aircraft falls back to when the IMU fails, so re-arming in
        // it must not depend on the IMU.
        const bool manual = controller != nullptr && controller->getMode() == MANUAL_MODE;
        result.imuHealthy      = manual || checkIMUHealth(imu);
        result.receiverLinked  = checkReceiverLink(rcLink);

        // Bypass motion-dependent checks — aircraft is already flying.
        result.gyroStable     = true;   // SKIP: gyro rotating in flight
        result.accelValid     = true;   // SKIP: accel != 1g when banked
        result.throttleMinimum = true;  // SKIP: throttle cut not required mid-flight
        LOG_WARN("INFLIGHT_REARM: throttle minimum check bypassed — ensure this path is not reachable on the ground.");
    }
    else
    {
        LOG_INF("=== Running Preflight Checks ===");

        result.imuHealthy      = checkIMUHealth(imu);
        result.gyroStable      = checkGyroStability(imu);
        result.accelValid      = checkAccelerometer(imu);
        result.receiverLinked  = checkReceiverLink(rcLink);
        result.throttleMinimum = checkThrottleMinimum(controller);
    }

    logResults(result);

    return result;
}

bool checkIMUHealth(arduflite::estimation::InertialSubsystem* imu)
{
    if (imu == nullptr)
    {
        LOG_ERR("Preflight: IMU pointer is null!");
        return false;
    }

    bool healthy = imu->healthy();
    if (!healthy)
    {
        LOG_ERR("Preflight: IMU is reporting unhealthy status");
    }

    return healthy;
}

bool checkGyroStability(arduflite::estimation::InertialSubsystem* imu)
{
    if (imu == nullptr)
    {
        return false;
    }

    // Average multiple gyro samples to filter out noise/vibration
    // Aircraft should be stationary during preflight check
    constexpr int NUM_SAMPLES = 10;
    constexpr int SAMPLE_DELAY_MS = 10;

    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;

    for (int i = 0; i < NUM_SAMPLES; i++)
    {
        // Vec3f directly: the unit is visible at the read (gyro_dps), so a
        // conversion into a second generic vector type bought nothing.
        const arduflite::Vec3f gyro = imu->state().gyro_dps;
        sumX += gyro.x;
        sumY += gyro.y;
        sumZ += gyro.z;

        if (i < NUM_SAMPLES - 1)
        {
            delay(SAMPLE_DELAY_MS);  // Brief delay between samples
        }
    }

    // Compute average
    float avgX = sumX / NUM_SAMPLES;
    float avgY = sumY / NUM_SAMPLES;
    float avgZ = sumZ / NUM_SAMPLES;

    // Check if average gyro values are within acceptable bias threshold
    float gyroBiasMax = ConfigRegistry::instance().get<float>(CONFIG_KEY_IMU_GYRO_BIAS_MAX_DPS);
    bool stable = (fabsf(avgX) < gyroBiasMax) &&
                  (fabsf(avgY) < gyroBiasMax) &&
                  (fabsf(avgZ) < gyroBiasMax);

    if (!stable)
    {
        LOG_ERR("Preflight: Gyro bias too high! Avg X=%.2f Y=%.2f Z=%.2f (max=%.2f)",
                avgX, avgY, avgZ, gyroBiasMax);
    }
    else
    {
        LOG_INF("Preflight: Gyro bias OK (avg X=%.2f Y=%.2f Z=%.2f)", avgX, avgY, avgZ);
    }

    return stable;
}

bool checkAccelerometer(arduflite::estimation::InertialSubsystem* imu)
{
    if (imu == nullptr)
    {
        return false;
    }

    const arduflite::Vec3f accel = imu->state().accel_g;

    // Calculate total acceleration magnitude
    float magnitude = sqrtf(accel.x * accel.x +
                            accel.y * accel.y +
                            accel.z * accel.z);

    // Check if magnitude is close to 1g (with tolerance)
    auto& config = ConfigRegistry::instance();
    float expectedG = config.get<float>(CONFIG_KEY_IMU_EXPECTED_G);
    float toleranceG = config.get<float>(CONFIG_KEY_IMU_GRAVITY_TOL_G);

    float deviation = fabsf(magnitude - expectedG);
    bool valid = (deviation < toleranceG);

    if (!valid)
    {
        LOG_ERR("Preflight: Accelerometer reading invalid! Magnitude=%.3fg (expected=%.2f±%.2f)",
                magnitude, expectedG, toleranceG);
    }

    return valid;
}

bool checkReceiverLink(arduflite::device::RcLink* rcLink)
{
    // If no CRSF rcLink is configured, pass this check
    // (might be using PWM rcLink or testing without rcLink)
    if (rcLink == nullptr)
    {
        LOG_WARN("Preflight: No CRSF rcLink configured, skipping link check");
        return true;
    }

    const arduflite::device::RcLinkStats stats = rcLink->stats();
    const bool hasStats = stats.valid;

    if (!hasStats)
    {
        LOG_ERR("Preflight: No rcLink link statistics available");
        return false;
    }

    uint8_t minLQ = ConfigRegistry::instance().get<uint8_t>(CONFIG_KEY_FS_MIN_LQ_ARM_PCT);
    bool linkOk = (stats.uplinkQuality_pct >= minLQ);

    if (!linkOk)
    {
        LOG_ERR("Preflight: Link quality too low! LQ=%u%% (min=%u%%)",
                stats.uplinkQuality_pct, minLQ);
    }

    return linkOk;
}

bool checkThrottleMinimum(ArduFliteController* controller)
{
    if (controller == nullptr)
    {
        LOG_ERR("Preflight: Controller pointer is null!");
        return false;
    }

    // Require throttle cut to be enabled before arming.
    // This prevents accidental motor spin-up when arming.
    bool throttleCut = controller->isThrottleCut();

    if (!throttleCut)
    {
        LOG_ERR("Preflight: Throttle is not cut! Cannot arm with throttle enabled.");
        return false;
    }

    return true;
}

void logResults(const PreflightResult& result)
{
    LOG_INF("=== Preflight Results ===");
    LOG_INF("  IMU Health:     %s", result.imuHealthy      ? "PASS" : "FAIL");
    LOG_INF("  Receiver Link:  %s", result.receiverLinked  ? "PASS" : "FAIL");

    if (result.inflightRearm)
    {
        // Motion-dependent checks were bypassed for inflight re-arm.
        LOG_INF("  Gyro Stability: SKIP (inflight re-arm)");
        LOG_INF("  Accelerometer:  SKIP (inflight re-arm)");
        LOG_INF("  Throttle Min:   SKIP (inflight re-arm)");
    }
    else
    {
        LOG_INF("  Gyro Stability: %s", result.gyroStable      ? "PASS" : "FAIL");
        LOG_INF("  Accelerometer:  %s", result.accelValid      ? "PASS" : "FAIL");
        LOG_INF("  Throttle Min:   %s", result.throttleMinimum ? "PASS" : "FAIL");
    }

    LOG_INF("  Overall:        %s", result.allPassed() ? "PASS - Ready to arm" : "FAIL - Cannot arm");
}

} // namespace PreflightCheck
