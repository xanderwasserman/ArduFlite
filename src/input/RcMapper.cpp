/**
 * RcMapper.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 02 August 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#include "src/input/RcMapper.h"

namespace arduflite::input {

void RcMapper::configure(std::uint8_t idx, const ChannelMap& map)
{
    if (idx < kChannels) { _maps[idx] = map; }
}

float RcMapper::shape(const ChannelMap& map, std::uint16_t us) noexcept
{
    switch (map.shape)
    {
        case ChannelShape::Unused:
            return 0.0f;

        case ChannelShape::DualThrow:
            return toBipolar(us);

        case ChannelShape::SingleThrow:
            return toUnipolar(us);

        case ChannelShape::Boolean:
            // Above centre, i.e. raw > 1024.
            return (us > 1500) ? 1.0f : 0.0f;

        case ChannelShape::TriState:
        {
            const float n = toUnipolar(us);
            if (n < map.thrLow)  { return -1.0f; }
            if (n > map.thrHigh) { return  1.0f; }
            return 0.0f;
        }
    }
    return 0.0f;
}

void RcMapper::apply(const device::RcFrame& frame)
{
    const std::uint8_t n = (frame.channelCount < kChannels) ? frame.channelCount : kChannels;

    for (std::uint8_t i = 0; i < n; ++i)
    {
        // Fire on the first frame and when the SHAPED value changes. A switch
        // compares positions, not microseconds: a transmitter that wobbles the
        // pulse by 1 us must not repeat an arm, nor "toggle" a requireToggle
        // channel that has not moved. A requireToggle channel only seeds on the
        // first frame (see ChannelMap).
        const float value   = shape(_maps[i], frame.channel_us[i]);
        const bool  changed = !_seeded || (value != _lastValue[i]);
        _lastValue[i] = value;

        if (!changed) { continue; }
        if (_maps[i].shape == ChannelShape::Unused)   { continue; }
        if (_maps[i].callback == nullptr)             { continue; }
        if (!_seeded && _maps[i].requireToggle)       { continue; }

        _maps[i].callback(i, value);
    }

    _seeded = true;
}

} // namespace arduflite::input
