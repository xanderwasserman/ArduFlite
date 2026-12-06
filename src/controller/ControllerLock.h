/**
 * ControllerLock.h
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 06 December 2026
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#ifndef ARDUFLITE_CONTROLLER_LOCK_H
#define ARDUFLITE_CONTROLLER_LOCK_H

#include <chrono>

#include "src/utils/Logging.h"

namespace arduflite::controller {

/// How long a WRITER to a controller (setpoints, resets, configuration) waits
/// for its lock. The control loops themselves never wait: they try once and
/// hold their previous output on a miss. A writer runs on the main loop or a
/// background task, so it can afford a short wait, but never an unbounded one.
inline constexpr std::chrono::milliseconds kWriterLockTimeout{ 5 };

/// Said once per missed write, so a dropped setpoint or reset is never silent.
inline void warnWriterLockMissed(const char* owner, const char* what)
{
    LOG_WARN("%s busy - %s dropped", owner, what);
}

} // namespace arduflite::controller

#endif // ARDUFLITE_CONTROLLER_LOCK_H
