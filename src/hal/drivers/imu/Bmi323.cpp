/**
 * Bmi323.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 02 August 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#include "src/hal/drivers/imu/Bmi323.h"

namespace arduflite::drivers {

namespace {

/// BMI323 words are little-endian, unlike the MPU-6500's big-endian samples.
constexpr std::uint16_t le16(const std::uint8_t* p)
{
    return static_cast<std::uint16_t>(p[0] | (static_cast<std::uint16_t>(p[1]) << 8));
}

constexpr std::int16_t le16s(const std::uint8_t* p)
{
    return static_cast<std::int16_t>(le16(p));
}

/// No encoding for that range.
constexpr std::uint8_t kNoRange = 0xFF;

constexpr std::uint8_t accelRangeIndex(std::uint8_t g)
{
    switch (g)
    {
        case 2:  return 0;
        case 4:  return 1;
        case 8:  return 2;
        case 16: return 3;
        default: return kNoRange;
    }
}

constexpr std::uint8_t gyroRangeIndex(std::uint16_t dps)
{
    switch (dps)
    {
        case 125:  return 0;
        case 250:  return 1;
        case 500:  return 2;
        case 1000: return 3;
        case 2000: return 4;
        default:   return kNoRange;
    }
}

} // namespace

Status Bmi323::readWord(std::uint8_t reg, std::uint16_t& out) const
{
    // Two dummy bytes, then the word. See the warning in the header.
    std::uint8_t raw[kI2cDummyBytes + 2]{};
    ARDUFLITE_TRY(_dev.readRegs(reg, raw, sizeof(raw)));

    out = le16(raw + kI2cDummyBytes);
    return Status::Ok;
}

Status Bmi323::writeWord(std::uint8_t reg, std::uint16_t value)
{
    // Writes carry NO dummy bytes — the prefix is a read-path artefact only.
    const std::uint8_t payload[2] = { static_cast<std::uint8_t>(value & 0xFF),
                                      static_cast<std::uint8_t>(value >> 8) };
    return _dev.writeRegs(reg, payload, sizeof(payload));
}

Status Bmi323::updateBits(std::uint8_t reg, std::uint16_t mask, std::uint16_t value)
{
    std::uint16_t current = 0;
    ARDUFLITE_TRY(readWord(reg, current));

    const std::uint16_t updated =
        static_cast<std::uint16_t>((current & static_cast<std::uint16_t>(~mask)) | (value & mask));
    return writeWord(reg, updated);
}

Status Bmi323::probe()
{
    if (readWord(kRegChipId, _chipId) != Status::Ok)
    {
        _health = device::SensorHealth::NotPresent;
        return Status::NotPresent;
    }

    // The ID lives in the low byte; the high byte carries a revision that
    // varies between parts, so comparing the whole word would reject valid
    // silicon.
    if ((_chipId & 0x00FF) != (kChipId & 0x00FF))
    {
        _health = device::SensorHealth::Degraded;
        return Status::NotPresent;
    }

    _health = device::SensorHealth::Ok;
    return Status::Ok;
}

InitStep Bmi323::initStep(std::uint8_t index, std::uint16_t /*attempt*/)
{
    using namespace std::chrono_literals;

    switch (index)
    {
        case 0:
            // Identify before writing: configuring whatever else answers at
            // this address is how an unrelated part gets bricked.
            return { probe() == Status::Ok ? Status::Ok : Status::NotPresent };

        case 1:
            // Bosch's driver waits 1500 us after a soft reset before touching
            // anything. Rounded up to a whole millisecond.
            return { writeWord(kRegCmd, kCmdSoftReset), 2ms };

        default:
        {
            // The reset drops the part back to suspend mode, so the chip ID has
            // to be re-read to bring the interface up before configuration.
            std::uint16_t ignored = 0;
            (void)readWord(kRegChipId, ignored);

            // High-performance mode on both, so neither duty-cycles. A 500 Hz
            // control loop reading a duty-cycled sensor gets repeats. Ranges are
            // part of the same words.
            Status status = writeWord(kRegAccConf, confWord(accelRangeIndex(_accelRange_g)));
            if (status == Status::Ok)
            {
                status = writeWord(kRegGyrConf, confWord(gyroRangeIndex(_gyroRange_dps)));
            }
            // Data is only meaningful once the first conversions are in.
            return { status, 20ms, true };
        }
    }
}

std::uint16_t Bmi323::confWord(std::uint8_t rangeIndex) const
{
    return static_cast<std::uint16_t>(kOdr400Hz |
                                      (rangeIndex << kRangePos) |
                                      (kModeHighPerformance << kModePos));
}

RegisterExpectation Bmi323::checkedRegister(std::uint8_t index) const
{
    constexpr std::uint16_t kMask = kOdrMask | kRangeMask | kModeMask;
    return (index == 0)
        ? RegisterExpectation{ kRegAccConf, kMask, confWord(accelRangeIndex(_accelRange_g)) }
        : RegisterExpectation{ kRegGyrConf, kMask, confWord(gyroRangeIndex(_gyroRange_dps)) };
}

Status Bmi323::begin()
{
    const Status status = StagedInit::run(
        [this](std::uint8_t index, std::uint16_t attempt) { return initStep(index, attempt); },
        _scheduler);
    if (status == Status::Ok) { configured(); }
    return status;
}

Status Bmi323::recover(hal::Clock::time_point now)
{
    _health = device::SensorHealth::Failed;
    const Status status = _recovery.advance(
        [this](std::uint8_t index, std::uint16_t attempt) { return initStep(index, attempt); },
        now);
    if (status == Status::Ok) { configured(); }
    return status;
}

void Bmi323::configured()
{
    _configuration.reset();
    _health = device::SensorHealth::Ok;
}

Status Bmi323::sample()
{
    // One burst covering ACC_X..GYR_Z — six 16-bit registers, twelve bytes,
    // behind the two dummy bytes. Accel and gyro therefore come from the same
    // instant, which the fusion filter assumes.
    std::uint8_t raw[kI2cDummyBytes + 12]{};
    const Status status = _dev.readRegs(kRegAccDataX, raw, sizeof(raw));
    if (status != Status::Ok)
    {
        _health = device::SensorHealth::Failed;
        return status;
    }

    const Status check = _configuration.poll(
        kCheckedRegisters,
        [this](std::uint8_t index) { return checkedRegister(index); },
        [this](std::uint8_t reg, std::uint16_t& value) { return readWord(reg, value); });
    if (check == Status::Corrupt)
    {
        _health = device::SensorHealth::Failed;
        return check;
    }

    const std::uint8_t* data = raw + kI2cDummyBytes;
    const auto now = _clock.now();

    _accel.accel_g = { le16s(data + 0) * _accelScale,
                       le16s(data + 2) * _accelScale,
                       le16s(data + 4) * _accelScale };
    _accel.time = now;

    _gyro.rate_dps = { le16s(data + 6)  * _gyroScale,
                       le16s(data + 8)  * _gyroScale,
                       le16s(data + 10) * _gyroScale };
    _gyro.time = now;

    _health = device::SensorHealth::Ok;
    return Status::Ok;
}

Status Bmi323::read(device::AccelSample& out) const { out = _accel; return Status::Ok; }
Status Bmi323::read(device::GyroSample& out)  const { out = _gyro;  return Status::Ok; }

Status Bmi323::setRange_g(std::uint8_t g)
{
    const std::uint8_t index = accelRangeIndex(g);
    if (index == kNoRange) { return Status::InvalidArg; }

    _accelRange_g = g;
    _accelScale   = static_cast<float>(g) / 32768.0f;
    return updateBits(kRegAccConf, kRangeMask, static_cast<std::uint16_t>(index << kRangePos));
}

Status Bmi323::setRange_dps(std::uint16_t dps)
{
    const std::uint8_t index = gyroRangeIndex(dps);
    if (index == kNoRange) { return Status::InvalidArg; }

    _gyroRange_dps = dps;
    _gyroScale     = static_cast<float>(dps) / 32768.0f;
    return updateBits(kRegGyrConf, kRangeMask, static_cast<std::uint16_t>(index << kRangePos));
}

} // namespace arduflite::drivers
