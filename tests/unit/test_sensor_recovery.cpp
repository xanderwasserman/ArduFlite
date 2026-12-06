/**
 * test_sensor_recovery.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 *
 * Runtime recovery of a sensor that lost its configuration (ADR-071): the
 * staged bring-up shared by begin() and recover(), detection through register
 * read-back, the attitude re-seed, and when the controller flies on the IMU
 * again.
 */
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "hal_host/HostPlatform.h"
#include "src/controller/ImuFailover.h"
#include "src/estimation/GravityAttitude.h"
#include "src/estimation/MadgwickEstimator.h"
#include "src/hal/drivers/common/StagedInit.h"
#include "src/hal/drivers/imu/Mpu6500.h"

using namespace arduflite;
using arduflite::drivers::InitStep;
using arduflite::drivers::StagedInit;
using arduflite::hal::host::FakeRegisterDevice;
using arduflite::hal::host::RecordingScheduler;
using arduflite::hal::host::VirtualClock;
using namespace std::chrono_literals;

// ── StagedInit ──────────────────────────────────────────────────────────────

TEST(StagedInit, AdvanceRunsOneStepPerCallAndHonoursEveryWait)
{
    std::vector<int> calls;
    const auto steps = [&](std::uint8_t index, std::uint16_t attempt) -> InitStep {
        calls.push_back(index * 10 + attempt);
        switch (index)
        {
            case 0:  return { Status::Ok, 10ms };
            case 1:  return { attempt < 2 ? Status::Busy : Status::Ok, 2ms };   // polls twice
            default: return { Status::Ok, 5ms, true };
        }
    };

    StagedInit init;
    VirtualClock clock;
    const auto at = [&](int ms) { clock.setUs(ms * 1000); return init.advance(steps, clock.now()); };

    EXPECT_EQ(at(0),  Status::Busy);   // step 0
    EXPECT_EQ(at(9),  Status::Busy);   // still waiting
    EXPECT_EQ(at(10), Status::Busy);   // step 1, attempt 0
    EXPECT_EQ(at(12), Status::Busy);   // step 1, attempt 1
    EXPECT_EQ(at(14), Status::Busy);   // step 1, attempt 2: done
    EXPECT_EQ(at(16), Status::Busy);   // step 2, last, needs 5 ms
    EXPECT_EQ(at(20), Status::Busy);
    EXPECT_EQ(at(21), Status::Ok);

    EXPECT_EQ(calls, (std::vector<int>{ 0, 10, 11, 12, 20 }));
}

TEST(StagedInit, AFailedStepEndsTheAttemptAndTheNextStartsOver)
{
    bool failStepOne = true;
    std::vector<int> indices;
    const auto steps = [&](std::uint8_t index, std::uint16_t) -> InitStep {
        indices.push_back(index);
        if (index == 1 && failStepOne) { return { Status::IoError }; }
        return { Status::Ok, 0ms, index == 1 };
    };

    StagedInit init;
    VirtualClock clock;
    EXPECT_EQ(init.advance(steps, clock.now()), Status::Busy);
    EXPECT_EQ(init.advance(steps, clock.now()), Status::IoError);

    failStepOne = false;
    EXPECT_EQ(init.advance(steps, clock.now()), Status::Busy);
    EXPECT_EQ(init.advance(steps, clock.now()), Status::Ok);
    EXPECT_EQ(indices, (std::vector<int>{ 0, 1, 0, 1 }));
}

// ── A sensor that resets itself ─────────────────────────────────────────────

class Mpu6500RecoveryTest : public ::testing::Test
{
protected:
    using Mpu = drivers::Mpu6500;

    void SetUp() override
    {
        dev.regs[Mpu::kRegWhoAmI] = Mpu::kWhoAmIExpected;
        ASSERT_EQ(imu.begin(), Status::Ok);
    }

    /// What a supply dip leaves behind: power-on defaults, asleep.
    void resetThePart()
    {
        dev.regs[Mpu::kRegPwrMgmt1]    = 0x40;
        dev.regs[Mpu::kRegGyroConfig]  = 0x00;
        dev.regs[Mpu::kRegAccelConfig] = 0x00;
    }

    Status recoverToCompletion()
    {
        for (int tick = 0; tick < 1000; ++tick)
        {
            const Status status = imu.recover(clock.now());
            if (status != Status::Busy) { return status; }
            clock.advanceMs(2);
        }
        return Status::Timeout;
    }

    FakeRegisterDevice dev;
    VirtualClock       clock;
    RecordingScheduler scheduler;
    Mpu                imu{ dev, clock, scheduler };
};

TEST_F(Mpu6500RecoveryTest, LostConfigurationIsDetectedAndStaysReported)
{
    resetThePart();

    int samples = 0;
    while (imu.sample() == Status::Ok && samples < 1000) { ++samples; }

    EXPECT_LE(samples, 6 * drivers::ConfigurationCheck::kInterval)
        << "every configuration register is read back within one rotation";
    EXPECT_EQ(imu.health(), device::SensorHealth::Failed);
    EXPECT_EQ(imu.sample(), Status::Corrupt)
        << "the data still reads fine, so the loss must latch until recovery";
}

TEST_F(Mpu6500RecoveryTest, RecoveryReconfiguresThePartWithoutBlocking)
{
    resetThePart();
    while (imu.sample() == Status::Ok) {}

    const std::size_t sleepsBefore = scheduler.sleepLog.size();
    ASSERT_EQ(recoverToCompletion(), Status::Ok);

    EXPECT_EQ(scheduler.sleepLog.size(), sleepsBefore) << "recover() runs in the 500 Hz task";
    EXPECT_EQ(dev.regs[Mpu::kRegPwrMgmt1], 0x01);
    EXPECT_EQ(dev.regs[Mpu::kRegGyroConfig] & 0x18, 0x08) << "500 dps";
    EXPECT_EQ(dev.regs[Mpu::kRegAccelConfig] & 0x18, 0x08) << "4 g";
    EXPECT_EQ(imu.health(), device::SensorHealth::Ok);
    EXPECT_EQ(imu.sample(), Status::Ok);
}

TEST_F(Mpu6500RecoveryTest, RecoveryNeverWritesToAPartThatNoLongerIdentifies)
{
    dev.regs[Mpu::kRegWhoAmI] = 0x00;
    const std::size_t writesBefore = dev.writeLog.size();

    EXPECT_EQ(imu.recover(clock.now()), Status::NotPresent);
    EXPECT_EQ(dev.writeLog.size(), writesBefore);
}

// ── The attitude re-seed ────────────────────────────────────────────────────

/// The seed must be what the filter itself would converge to: a convention
/// mismatch here would hand the controller a mirrored attitude.
TEST(GravityAttitude, MatchesWhatTheFilterConvergesTo)
{
    // Rolled and pitched both ways at once, so a swapped or mirrored axis shows.
    const Vec3f seenAccel{ 0.17f, -0.34f, 0.92f };

    estimation::MadgwickEstimator converged;
    converged.begin(500.0f);
    for (int i = 0; i < 20000; ++i) { converged.update(Vec3f{}, seenAccel, 0.002f); }

    estimation::MadgwickEstimator seeded;
    seeded.begin(500.0f);
    seeded.setOrientation(estimation::attitudeFromGravity(seenAccel, converged.euler_deg().yaw));

    EXPECT_NEAR(seeded.euler_deg().roll,  converged.euler_deg().roll,  0.5f);
    EXPECT_NEAR(seeded.euler_deg().pitch, converged.euler_deg().pitch, 0.5f);
    EXPECT_NEAR(seeded.euler_deg().yaw,   converged.euler_deg().yaw,   0.5f);
}

// ── Back to the stabilised modes ────────────────────────────────────────────

TEST(ImuFailover, LeavesAtOnceAndReturnsOnlyAfterTheIMUStaysHealthy)
{
    using Transition = ImuFailover::Transition;
    ImuFailover failover;
    VirtualClock clock;
    const auto at = [&](int ms, bool healthy) { clock.setUs(ms * 1000); return failover.update(healthy, clock.now()); };

    EXPECT_EQ(at(0,    true),  Transition::None);
    EXPECT_EQ(at(10,   false), Transition::Failed);
    EXPECT_EQ(at(20,   true),  Transition::None);
    EXPECT_EQ(at(900,  true),  Transition::None);
    EXPECT_EQ(at(950,  false), Transition::None) << "a blip restarts the wait";
    EXPECT_EQ(at(960,  true),  Transition::None);
    EXPECT_EQ(at(1959, true),  Transition::None);
    EXPECT_EQ(at(1960, true),  Transition::Recovered);
    EXPECT_FALSE(failover.active());
}
