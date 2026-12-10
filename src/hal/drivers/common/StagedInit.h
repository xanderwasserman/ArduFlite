/**
 * StagedInit.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#ifndef ARDUFLITE_HAL_DRIVERS_COMMON_STAGED_INIT_H
#define ARDUFLITE_HAL_DRIVERS_COMMON_STAGED_INIT_H

#include <chrono>
#include <cstdint>

#include "src/hal/core/Status.h"
#include "src/hal/platform/Clock.h"
#include "src/hal/platform/Scheduler.h"

namespace arduflite::drivers {

/// What one step of a driver's bring-up did.
struct InitStep
{
    /// Ok: the step is done. Busy: repeat it after `wait` (polling a status
    /// register). Anything else: the bring-up failed.
    Status status = Status::Ok;

    /// How long the part needs before the next step, or before the repeat.
    std::chrono::milliseconds wait{ 0 };

    /// This was the final step.
    bool last = false;
};

/**
 * @brief Runs a driver's bring-up, written once as numbered steps.
 *
 * A driver describes its power-up sequence as `InitStep step(index, attempt)`:
 * step `index` (from 0), tried for the `attempt`-th time (from 0, for steps that
 * poll). The same steps then run two ways:
 *
 * - run() at boot: straight through, sleeping between steps.
 * - advance() during runtime recovery: at most one step per call, honouring
 *   the waits by time instead of sleeping, so the sampling task never blocks.
 *
 * One description, so the boot and recovery sequences cannot drift apart.
 */
class StagedInit
{
public:
    template <typename StepFn>
    static Status run(StepFn&& step, hal::Scheduler& scheduler)
    {
        std::uint8_t  index   = 0;
        std::uint16_t attempt = 0;
        for (;;)
        {
            const InitStep result = step(index, attempt);
            if (result.status == Status::Busy)
            {
                ++attempt;
            }
            else if (result.status != Status::Ok)
            {
                return result.status;
            }
            else if (result.last)
            {
                if (result.wait.count() > 0) { scheduler.sleepFor(result.wait); }
                return Status::Ok;
            }
            else
            {
                ++index;
                attempt = 0;
            }
            if (result.wait.count() > 0) { scheduler.sleepFor(result.wait); }
        }
    }

    /**
     * @brief Run the next due step, if any.
     *
     * @return Busy while the bring-up is in progress, Ok once it has completed,
     *         or the failing step's error. Ok and errors end the run: the next
     *         call starts again from step 0.
     */
    template <typename StepFn>
    Status advance(StepFn&& step, hal::Clock::time_point now)
    {
        if (_active && now < _due) { return Status::Busy; }
        if (_finishing)
        {
            _finishing = false;
            _active    = false;
            return Status::Ok;
        }
        if (!_active)
        {
            _active  = true;
            _index   = 0;
            _attempt = 0;
        }

        const InitStep result = step(_index, _attempt);
        _due = now + result.wait;

        if (result.status == Status::Busy)
        {
            ++_attempt;
            return Status::Busy;
        }
        if (result.status != Status::Ok)
        {
            _active = false;
            return result.status;
        }
        if (result.last)
        {
            // The part may still need settling time after the final write.
            _finishing = result.wait.count() > 0;
            if (_finishing) { return Status::Busy; }
            _active = false;
            return Status::Ok;
        }

        ++_index;
        _attempt = 0;
        return Status::Busy;
    }

    /// Abandon a run in progress; the next advance() starts from step 0.
    void reset() noexcept { _active = false; _finishing = false; }

private:
    bool          _active    = false;
    bool          _finishing = false;
    std::uint8_t  _index     = 0;
    std::uint16_t _attempt   = 0;
    hal::Clock::time_point _due{};
};

} // namespace arduflite::drivers

#endif // ARDUFLITE_HAL_DRIVERS_COMMON_STAGED_INIT_H
