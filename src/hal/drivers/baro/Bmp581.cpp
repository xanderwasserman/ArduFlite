/**
 * Bmp581.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 02 August 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#include "src/hal/drivers/baro/Bmp581.h"

namespace arduflite::drivers {

namespace {

/// 24-bit little-endian, XLSB first.
constexpr std::uint32_t le24(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16);
}

/// Same, sign-extended from 24 to 32 bits — temperature can be negative.
constexpr std::int32_t le24s(const std::uint8_t* p)
{
    const std::uint32_t raw = le24(p);
    return (raw & 0x00800000u) ? static_cast<std::int32_t>(raw | 0xFF000000u)
                               : static_cast<std::int32_t>(raw);
}

} // namespace

Status Bmp581::probe()
{
    if (_dev.readReg(kRegChipId, _chipId) != Status::Ok)
    {
        _health = device::SensorHealth::NotPresent;
        return Status::NotPresent;
    }

    if (_chipId != kChipId)
    {
        _health = device::SensorHealth::Degraded;
        return Status::NotPresent;
    }

    _health = device::SensorHealth::Ok;
    return Status::Ok;
}

InitStep Bmp581::initStep(std::uint8_t index, std::uint16_t /*attempt*/)
{
    using namespace std::chrono_literals;

    switch (index)
    {
        case 0:
            // Identify before writing: configuring whatever else answers at
            // this address is how an unrelated part gets bricked.
            return { probe() == Status::Ok ? Status::Ok : Status::NotPresent };

        case 1:
            // The part reloads its trimming from NVM during startup, exactly as
            // the BMP280 does — the difference is that it applies the trimming
            // ITSELF, so there is no coefficient block for us to read too early
            // (ADR-030).
            return { _dev.writeReg(kRegCmd, kCmdSoftReset), 5ms };

        default:
        {
            // Pressure enabled, pressure oversampled x16 for resolution,
            // temperature x1 — temperature is only needed to compensate
            // pressure, which the part does internally, so oversampling it
            // costs conversion time for nothing.
            //
            // Normal mode at 50 Hz, with deep-sleep disabled: a part that
            // duty-cycles itself hands the altitude filter repeats of the same
            // conversion. One conversion period passes before the first reading
            // is meaningful.
            Status status = _dev.writeReg(kRegOsrConfig, kOsrValue);
            if (status == Status::Ok) { status = _dev.writeReg(kRegOdrConfig, kOdrValue); }
            return { status, 25ms, true };
        }
    }
}

RegisterExpectation Bmp581::checkedRegister(std::uint8_t index) const
{
    return (index == 0) ? RegisterExpectation{ kRegOsrConfig, 0x7F, kOsrValue }
                        : RegisterExpectation{ kRegOdrConfig, 0xFF, kOdrValue };
}

Status Bmp581::readCheck(std::uint8_t reg, std::uint16_t& value)
{
    std::uint8_t byte = 0;
    const Status status = _dev.readReg(reg, byte);
    value = byte;
    return status;
}

Status Bmp581::begin()
{
    const Status status = StagedInit::run(
        [this](std::uint8_t index, std::uint16_t attempt) { return initStep(index, attempt); },
        _scheduler);
    if (status == Status::Ok) { configured(); }
    return status;
}

Status Bmp581::recover(hal::Clock::time_point now)
{
    _health = device::SensorHealth::Failed;
    const Status status = _recovery.advance(
        [this](std::uint8_t index, std::uint16_t attempt) { return initStep(index, attempt); },
        now);
    if (status == Status::Ok) { configured(); }
    return status;
}

void Bmp581::configured()
{
    _configuration.reset();
    _health = device::SensorHealth::Ok;
}

Status Bmp581::sample()
{
    // Six bytes, 0x1D..0x22: temperature THEN pressure. The BMP280 had them the
    // other way round, so a copied offset silently swaps the two.
    std::uint8_t raw[6]{};
    const Status status = _dev.readRegs(kRegTempData, raw, sizeof(raw));
    if (status != Status::Ok)
    {
        _health = device::SensorHealth::Failed;
        return status;
    }

    const Status check = _configuration.poll(
        kCheckedRegisters,
        [this](std::uint8_t index) { return checkedRegister(index); },
        [this](std::uint8_t reg, std::uint16_t& value) { return readCheck(reg, value); });
    if (check == Status::Corrupt)
    {
        _health = device::SensorHealth::Failed;
        return check;
    }

    // Compensated by the part. No polynomial, no coefficients.
    _baro.temp_c      = static_cast<float>(le24s(raw + 0)) / 65536.0f;
    _baro.pressure_pa = static_cast<float>(le24(raw + 3))  / 64.0f;
    _baro.time        = _clock.now();

    _health = device::SensorHealth::Ok;
    return Status::Ok;
}

Status Bmp581::read(device::BaroSample& out) const
{
    out = _baro;
    return Status::Ok;
}

} // namespace arduflite::drivers
