/**
 * ImuFailover.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#ifndef ARDUFLITE_CONTROLLER_IMU_FAILOVER_H
#define ARDUFLITE_CONTROLLER_IMU_FAILOVER_H

#include <chrono>
#include <cstdint>
#include <optional>

#include "src/hal/platform/Clock.h"

/**
 * @brief When to leave the stabilised modes on an IMU failure, and when to
 *        return to them.
 *
 * Out at once: the first unhealthy reading demotes to MANUAL_MODE. Back only
 * after the IMU has stayed healthy for kReengageDelay: the estimate is re-seeded
 * when the readings return (InertialSubsystem), and this is the time it gets to
 * settle before a controller flies on it. Any unhealthy reading restarts the
 * wait (ADR-071).
 */
class ImuFailover
{
public:
    static constexpr std::chrono::milliseconds kReengageDelay{ 1000 };

    enum class Transition : std::uint8_t
    {
        None,
        Failed,      ///< demote to MANUAL_MODE now
        Recovered,   ///< restore the mode flown before the failure
    };

    Transition update(bool imuHealthy, arduflite::hal::Clock::time_point now)
    {
        if (!imuHealthy)
        {
            _healthySince.reset();
            if (_active) { return Transition::None; }
            _active = true;
            return Transition::Failed;
        }

        if (!_active) { return Transition::None; }
        if (!_healthySince)
        {
            _healthySince = now;
            return Transition::None;
        }
        if (now - *_healthySince < kReengageDelay) { return Transition::None; }

        _active = false;
        _healthySince.reset();
        return Transition::Recovered;
    }

    [[nodiscard]] bool active() const { return _active; }

private:
    bool _active = false;
    std::optional<arduflite::hal::Clock::time_point> _healthySince;
};

#endif // ARDUFLITE_CONTROLLER_IMU_FAILOVER_H
