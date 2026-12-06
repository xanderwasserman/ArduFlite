/**
 * test_pwm_actuator_bank.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 *
 * Licensed under the MIT License. See LICENSE file for details.
 *
 * The disarm latch. disable() must stop every later commit() from reaching a
 * servo, and arming again must clear it: a latch nothing clears leaves the
 * aircraft with no outputs after its first disarm.
 */
#include <gtest/gtest.h>

#include "src/hal/drivers/out/PwmActuatorBank.h"
#include "hal_host/HostPlatform.h"

using arduflite::Status;
using arduflite::device::ActuatorChannelConfig;
using arduflite::drivers::PwmActuatorBank;
using arduflite::drivers::PwmChannelTuning;
using arduflite::hal::PwmOut;
using arduflite::hal::host::RecordingPwmOut;
using arduflite::hal::host::VirtualClock;

TEST(PwmActuatorBank, DisableLatchesUntilEnableThenSlewsFromNeutral)
{
    VirtualClock    clock;
    RecordingPwmOut pin(&clock);
    PwmOut*         pins[] = { &pin };
    const PwmChannelTuning tuning[] = { { 1000, 1500, 2000, 50 } };

    ActuatorChannelConfig cfg{};
    cfg.role           = "elevator";
    cfg.maxSlew_perSec = 1.0f;   // full deflection in one second

    PwmActuatorBank bank(pins, tuning, clock);
    ASSERT_EQ(bank.begin({ &cfg, 1 }), Status::Ok);
    auto* elevator = bank.byRole("elevator");
    ASSERT_NE(elevator, nullptr);

    elevator->stage(1.0f);
    (void)bank.commit();
    clock.advanceMs(500);
    ASSERT_TRUE(bank.commit().allOk());
    EXPECT_EQ(pin.lastMicroseconds(), 1750);

    ASSERT_EQ(bank.disable(), Status::Ok);
    EXPECT_EQ(pin.lastMicroseconds(), 1500) << "disable() drives the failsafe neutral";

    const std::size_t writesWhileDisabled = pin.writes.size();
    elevator->stage(1.0f);
    clock.advanceMs(500);
    EXPECT_FALSE(bank.commit().allOk());
    EXPECT_EQ(pin.writes.size(), writesWhileDisabled) << "a disabled bank drives nothing";

    ASSERT_EQ(bank.enable(), Status::Ok);
    clock.advanceMs(500);
    ASSERT_TRUE(bank.commit().allOk());
    EXPECT_EQ(pin.lastMicroseconds(), 1500)
        << "the time spent disabled must not count towards the slew limit";

    clock.advanceMs(100);
    ASSERT_TRUE(bank.commit().allOk());
    EXPECT_EQ(pin.lastMicroseconds(), 1550);
}
