/**
 * PwmActuatorBank.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 02 August 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 *
 * @brief PWM implementation of Actuator / ActuatorBank.
 *
 * Per-output calibration (endpoints, inversion, trim, travel limits, slew) lives
 * on PwmActuator because it must apply to EVERY writer — controller, manual
 * passthrough and failsafe alike. Airframe mixing does not live here.
 */
#ifndef ARDUFLITE_HAL_DRIVERS_OUT_PWMACTUATORBANK_H
#define ARDUFLITE_HAL_DRIVERS_OUT_PWMACTUATORBANK_H

#include <array>
#include <atomic>
#include <span>

#include "src/hal/core/Result.h"
#include "src/hal/device/Actuator.h"
#include "src/hal/platform/Clock.h"
#include "src/hal/platform/Io.h"

namespace arduflite::drivers {

/// Transport-specific tuning — deliberately NOT in ActuatorChannelConfig.
struct PwmChannelTuning
{
    std::uint16_t minPulse_us     = 1000;
    std::uint16_t neutralPulse_us = 1500;
    std::uint16_t maxPulse_us     = 2000;
    std::uint16_t frameRate_hz    = 50;
};

/// A hobby servo's travel, derived from the angles the config stores.
struct ServoTravel
{
    PwmChannelTuning tuning{};
    /// True when neutral ± deflection ran past the 0-180 degree sweep, so one
    /// side was cut short to the servo's end stop.
    bool limitedBySweep = false;
};

/**
 * @brief Pulse window for a servo whose full ±1 command reaches ±deflection.
 *
 * Commands SCALE onto the travel: half stick is half the deflection. The
 * window is neutral ± deflection, within the 0-180 degree sweep that minUs and
 * maxUs span.
 *
 * @param minUs, maxUs     pulse widths at 0 and 180 degrees
 * @param neutral_deg      surface neutral, degrees of sweep
 * @param deflection_deg   travel either side of neutral at full command
 */
[[nodiscard]] ServoTravel servoTravelFromDegrees(std::uint16_t minUs, std::uint16_t maxUs,
                                                 float neutral_deg, float deflection_deg) noexcept;

class PwmActuator final : public device::Actuator
{
public:
    Status bind(hal::PwmOut& out, const PwmChannelTuning& tuning,
                const device::ActuatorChannelConfig& cfg, const hal::Clock& clock);

    void stage(float normalised) override;

    [[nodiscard]] float                 lastCommand() const override { return _last; }
    [[nodiscard]] device::ActuatorState state()       const override { return _state; }
    [[nodiscard]] device::ActuatorKind  kind()        const override { return _cfg.kind; }
    [[nodiscard]] const char*           role()        const override { return _cfg.role; }

    /// Convert the staged command to a pulse and push it. Called by the bank.
    void flush();

    /// Apply this channel's FailsafeAction. Latching channels are never actuated.
    void applyFailsafe();

    /// Restart slew timing after the bank was disabled, so the first flush
    /// measures no elapsed time and the output slews away from its failsafe
    /// position instead of jumping. Called by the bank, from commit().
    void resume() { _slewSeeded = false; }

    [[nodiscard]] std::uint16_t toPulseUs(float normalised) const;

private:
    hal::PwmOut*                  _out   = nullptr;
    const hal::Clock*             _clock = nullptr;
    PwmChannelTuning              _tuning{};
    device::ActuatorChannelConfig _cfg{};

    float                  _staged = 0.0f;   ///< raw, pre-slew
    float                  _last   = 0.0f;   ///< post-slew, post-clamp
    hal::Clock::time_point _lastSlew{};
    bool                   _slewSeeded = false;
    device::ActuatorState  _state  = device::ActuatorState::Ok;
};

class PwmActuatorBank final : public device::ActuatorBank
{
public:
    static constexpr std::uint8_t kMaxChannels = 8;

    PwmActuatorBank(std::span<hal::PwmOut* const> pins,
                    std::span<const PwmChannelTuning> tuning,
                    const hal::Clock& clock);

    Status begin(std::span<const device::ActuatorChannelConfig> cfgs) override;

    [[nodiscard]] std::span<device::Actuator* const> actuators() override
    {
        return { _ptrs.data(), _count };
    }
    [[nodiscard]] device::Actuator* byRole(std::string_view role) override;

    device::CommitResult commit() override;
    Status               disable() override;
    Status               enable() override;

    [[nodiscard]] std::uint16_t nativeRate_hz() const override { return _frameHz; }
    [[nodiscard]] const char*   transport()     const override { return "PWM"; }

private:
    std::span<hal::PwmOut* const>     _pins;
    std::span<const PwmChannelTuning> _tuning;
    const hal::Clock&                 _clock;

    std::array<PwmActuator, kMaxChannels>       _channels{};
    std::array<device::Actuator*, kMaxChannels> _ptrs{};
    std::uint8_t                                _count   = 0;
    std::uint16_t                               _frameHz = 50;

    /// Latched by disable() and cleared by enable(), from any task; checked by
    /// commit(), which is a no-op while it is set. A disarm that has to wait for
    /// a lock is not a disarm.
    std::atomic<bool> _disabled{ false };

    /// Whether the previous commit() found the bank disabled. Touched only by
    /// commit(), so the channels' slew state stays single-writer.
    bool _skippedLastCommit = false;
};

} // namespace arduflite::drivers

#endif // ARDUFLITE_HAL_DRIVERS_OUT_PWMACTUATORBANK_H
