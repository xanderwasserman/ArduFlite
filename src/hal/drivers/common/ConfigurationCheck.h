/**
 * ConfigurationCheck.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#ifndef ARDUFLITE_HAL_DRIVERS_COMMON_CONFIGURATION_CHECK_H
#define ARDUFLITE_HAL_DRIVERS_COMMON_CONFIGURATION_CHECK_H

#include <cstdint>

#include "src/hal/core/Status.h"

namespace arduflite::drivers {

/// One configuration register and the bits of it the driver set.
struct RegisterExpectation
{
    std::uint8_t  reg   = 0;
    std::uint16_t mask  = 0;
    std::uint16_t value = 0;
};

/**
 * @brief Detects a part that has silently lost its configuration.
 *
 * A sensor reset by a supply dip or a static discharge comes back at its
 * power-on defaults — usually asleep, on different ranges — while its data
 * registers still read without error. Nothing in the data says so. This reads
 * one configuration register back every `interval` samples, in rotation, and
 * latches the first mismatch until the driver is reconfigured (ADR-071).
 *
 * The driver supplies the expectations (computed from its current settings, so
 * a range change is reflected) and the register read (word-addressed parts
 * read 16 bits; byte-addressed parts widen).
 */
class ConfigurationCheck
{
public:
    /// Samples between read-backs: one small extra read every this many.
    static constexpr std::uint16_t kInterval = 50;

    /**
     * @param count  how many registers the driver checks
     * @param expect `RegisterExpectation(std::uint8_t index)`, index < count
     * @param read   `Status(std::uint8_t reg, std::uint16_t& value)`
     * @return Ok, Corrupt once a mismatch has been seen (latched), or the
     *         read's error. Most calls do nothing and return Ok.
     */
    template <typename Expect, typename Read>
    Status poll(std::uint8_t count, Expect&& expect, Read&& read)
    {
        if (_lost)                     { return Status::Corrupt; }
        if (count == 0)                { return Status::Ok; }
        if (++_sinceCheck < kInterval) { return Status::Ok; }
        _sinceCheck = 0;

        const RegisterExpectation e = expect(_next);
        _next = static_cast<std::uint8_t>((_next + 1) % count);

        std::uint16_t value = 0;
        if (const Status s = read(e.reg, value); s != Status::Ok) { return s; }

        if ((value & e.mask) != (e.value & e.mask))
        {
            _lost = true;
            return Status::Corrupt;
        }
        return Status::Ok;
    }

    /// The driver has (re)written its configuration.
    void reset() noexcept
    {
        _lost       = false;
        _sinceCheck = 0;
        _next       = 0;
    }

    [[nodiscard]] bool lost() const noexcept { return _lost; }

private:
    bool          _lost       = false;
    std::uint16_t _sinceCheck = 0;
    std::uint8_t  _next       = 0;
};

} // namespace arduflite::drivers

#endif // ARDUFLITE_HAL_DRIVERS_COMMON_CONFIGURATION_CHECK_H
