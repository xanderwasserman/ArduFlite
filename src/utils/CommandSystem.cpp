/**
 * CommandSystem.cpp
 *
 * ArduFlite - Advanced Flight Controller Framework
 * Author: Alexander Wasserman | Version: 1.0 | 16 April 2025
 *
 * Licensed under the MIT License. See LICENSE file for details.
 */
#include "src/hal/board/Board.h"
#include "src/utils/CommandSystem.h"
#include "src/mission_planner/MissionPlanner.h"
#include "src/state/GroundSafety.h"
#include "src/utils/Logging.h"
#include "src/utils/ConfigHelpers.h"
#include "src/utils/ControlMixer.h"
#include "include/ConfigKeys.h"
#include "include/AircraftConfiguration.h"
#include "src/telemetry/flash/ArduFliteFlashTelemetry.h"

extern MissionPlanner           mission;
extern ArduFliteFlashTelemetry  flashTelemetry;

CommandSystem& CommandSystem::instance()
{
    static CommandSystem _inst;
    return _inst;
}

CommandSystem::CommandSystem()
{
    // Create a queue that can hold 100 SystemCommand items.
    commandQueue_ = xQueueCreate(100, sizeof(SystemCommand));
    if (!commandQueue_)
    {
        LOG_ERR("FATAL: Failed to create CommandSystem queue — system will restart.");
        arduflite::board::Board::instance().system().reboot();
    }
}

CommandSystem::~CommandSystem()
{
    if (commandQueue_) {
        vQueueDelete(commandQueue_);
    }
}

bool CommandSystem::pushCommand(const SystemCommand& cmd)
{
    if (!commandQueue_)
    {
        LOG_ERR("CommandSystem: no queue — command dropped!");
        return false;
    }
    // Never block producers such as RC callbacks; stale setpoints are worse than
    // dropped setpoints under queue pressure.
    if (xQueueSend(commandQueue_, &cmd, 0) != pdPASS)
    {
        static unsigned long lastWarnMs = 0;
        const unsigned long nowMs = static_cast<unsigned long>(
            arduflite::board::Board::instance().clock().now()
                .time_since_epoch().count() / 1000);
        if (nowMs - lastWarnMs > 1000)
        {
            LOG_WARN("CommandSystem: queue full — command dropped");
            lastWarnMs = nowMs;
        }
        return false;
    }
    return true;
}

void CommandSystem::processCommands(ArduFliteController* controller, arduflite::estimation::InertialSubsystem* imu,
                                     arduflite::device::RcLink* rcLink)
{
    if (!commandQueue_) return;
    if (calibrating_) { finishCalibration(controller, imu); }

    SystemCommand cmd;

    // Process up to MAX_COMMANDS_PER_TICK pending commands (non-blocking)
    // This prevents queue backup during rapid command sequences
    static constexpr int MAX_COMMANDS_PER_TICK = 10;
    int processed = 0;

    while (processed < MAX_COMMANDS_PER_TICK &&
           xQueueReceive(commandQueue_, &cmd, 0) == pdTRUE)
    {
        processed++;

        switch (cmd.type)
        {
            case CMD_RESET:
            {
                // Checked here as well as at each source, as for calibration:
                // the request may have been queued on state that has changed.
                if (controller != nullptr &&
                    groundCommandBlock(controller->isArmed(), getFlightState()) != GroundBlock::None)
                {
                    LOG_ERR("Reboot refused: armed or in flight.");
                    break;
                }
                LOG_DBG("Processing RESET command...");
                arduflite::board::Board::instance().system().reboot();
                break;
            }

            case CMD_CALIBRATE:
            {
                LOG_DBG("Processing CALIBRATE command...");
                if (imu == nullptr || controller == nullptr)
                {
                    LOG_ERR("CMD_CALIBRATE: requires non-null IMU and Controller pointers - one is missing.");
                    break;
                }
                if (calibrating_)
                {
                    LOG_WARN("IMU calibration already running.");
                    break;
                }
                // Checked here as well as at each source: the button reaches
                // this queue without a check of its own, and pausing the
                // control loops in flight is not recoverable.
                if (groundCommandBlock(controller->isArmed(), getFlightState()) != GroundBlock::None)
                {
                    LOG_ERR("IMU calibration refused: armed or in flight.");
                    break;
                }
                if (const arduflite::Status status = imu->startCalibration(
                        arduflite::estimation::CalibrationService::Kind::Inertial);
                    status != arduflite::Status::Ok)
                {
                    LOG_ERR("IMU calibration not started: %s", arduflite::toString(status));
                    break;
                }

                // The control loops pause, deliberately: calibration needs the
                // airframe still, and surfaces answering the sticks during it
                // are confusing and a finger hazard. This loop keeps running
                // and draining commands; finishCalibration() resumes them.
                // Telemetry keeps running too: the sampling task accumulates
                // the calibration while it ticks.
                controller->pauseTasks();
                calibrating_ = true;
                LOG_INF("IMU calibration started. Keep the aircraft still until it reports complete.");
                break;
            }

            case CMD_SET_MODE:
            {
                LOG_DBG("Processing CMD_SET_MODE: mode = %d", cmd.mode);
                if (controller != nullptr)
                {
                    controller->setMode(cmd.mode);
                }
                else
                {
                    LOG_ERR("CMD_SET_MODE: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_SETPOINT:
            {
                LOG_DBG("Processing CMD_SET_SETPOINT: roll=%.3f, pitch=%.3f, yaw=%.3f",
                        cmd.setpointRoll, cmd.setpointPitch, cmd.setpointYaw);

                if (controller != nullptr)
                {
                    // Dispatch on what the value IS, never on the mode: a value
                    // scaled for one interpretation and delivered as another is
                    // how a deg/s value ends up on a servo.
                    switch (cmd.setpointKind)
                    {
                        case SystemCommand::SetpointKind::Sticks:
                            ControlMixer::applySticks(*controller,
                                toAxisCommand(cmd.setpointRoll, cmd.setpointPitch, cmd.setpointYaw));
                            break;
                        case SystemCommand::SetpointKind::Attitude:
                            controller->setAttitudeSetpoint(
                                AttitudeDeg{ cmd.setpointRoll, cmd.setpointPitch, cmd.setpointYaw });
                            break;
                        case SystemCommand::SetpointKind::Rate:
                            controller->setRateSetpoint(
                                AngularRateDps{ cmd.setpointRoll, cmd.setpointPitch, cmd.setpointYaw });
                            break;
                        case SystemCommand::SetpointKind::Manual:
                            controller->setManualCommand(
                                toAxisCommand(cmd.setpointRoll, cmd.setpointPitch, cmd.setpointYaw));
                            break;
                    }
                }
                else
                {
                    LOG_ERR("CMD_SET_SETPOINT: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_MISSION:
            {
                LOG_DBG("Processing CMD_SET_MISSION: state=%s", cmd.x_value ? "START" : "STOP");

                if (cmd.x_value && !mission.isRunning())
                {
                    mission.start();
                }
                else if (!cmd.x_value && mission.isRunning())
                {
                    mission.stop();
                }
                break;
            }

            case CMD_SET_ARM:
            {
                LOG_DBG("Processing CMD_SET_ARM: state=%s", cmd.x_value ? "YES" : "NO");
                if (controller != nullptr)
                {
                    if (cmd.x_value && calibrating_)
                    {
                        LOG_ERR("ARM REJECTED - IMU calibration in progress.");
                    }
                    else if (cmd.x_value)
                    {
                        // Run preflight checks and arm if passed
                        bool armed = controller->arm(rcLink);
                        if (!armed)
                        {
                            LOG_ERR("ARM REJECTED - preflight checks failed!");
                        }
                        else
                        {
#if AIRCRAFT_TYPE == AIRCRAFT_TYPE_POWERED
                            // Start logging only when both armed AND throttle cut is off.
                            // If throttle cut is still active, logging is deferred until
                            // the pilot releases it (handled in CMD_SET_THROTTLE_CUT).
                            if (!flashTelemetry.isLogging() && !controller->isThrottleCut())
                            {
                                if (!flashTelemetry.startLogging())
                                {
                                    LOG_ERR("Flight log FAILED to start on arm — flight will NOT be recorded!");
                                }
                            }
                            else if (flashTelemetry.isLogging())
                            {
                                LOG_INF("Flash log already active — not restarting on re-arm.");
                            }
                            else
                            {
                                LOG_INF("Throttle cut active — logging deferred until throttle cut is released.");
                            }
#else
                            // AIRCRAFT_TYPE_GLIDER: no logging action on arm — logging starts
                            // on INFLIGHT transition in StateManagement.cpp instead.
#endif
                        }
                    }
                    else
                    {
                        controller->disarm();
                        if (flashTelemetry.isLogging() &&
                            (imu == nullptr || getFlightState() != INFLIGHT))
                        {
                            flashTelemetry.stopLogging();
                        }
                    }
                }
                else
                {
                    LOG_ERR("CMD_SET_ARM: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_THROTTLE_CUT:
            {
                LOG_DBG("Processing CMD_SET_THROTTLE_CUT: state=%s", cmd.x_value ? "YES" : "NO");
                if (controller != nullptr)
                {
                    controller->cutThrottle(cmd.x_value);
#if AIRCRAFT_TYPE == AIRCRAFT_TYPE_POWERED
                    // Throttle cut released while armed — begin logging now.
                    // Covers the case where the pilot arms first, then enables the motor.
                    if (!cmd.x_value && controller->isArmed() && !flashTelemetry.isLogging())
                    {
                        if (!flashTelemetry.startLogging())
                        {
                            LOG_ERR("Flight log FAILED to start on throttle-cut release — flight will NOT be recorded!");
                        }
                    }
#endif
                }
                else
                {
                    LOG_ERR("CMD_SET_THROTTLE_CUT: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_SETPOINT_ROLL:
            {
                LOG_DBG("Processing CMD_SET_SETPOINT_ROLL: roll=%.3f", cmd.setpointRoll);
                if (controller != nullptr)
                {
                    controller->setAttitudeSetpointAxis(0, cmd.setpointRoll);
                }
                else
                {
                    LOG_ERR("CMD_SET_SETPOINT_ROLL: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_SETPOINT_PITCH:
            {
                LOG_DBG("Processing CMD_SET_SETPOINT_PITCH: pitch=%.3f", cmd.setpointPitch);
                if (controller != nullptr)
                {
                    controller->setAttitudeSetpointAxis(1, cmd.setpointPitch);
                }
                else
                {
                    LOG_ERR("CMD_SET_SETPOINT_PITCH: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_SETPOINT_YAW:
            {
                LOG_DBG("Processing CMD_SET_SETPOINT_YAW: yaw=%.3f", cmd.setpointYaw);
                if (controller != nullptr)
                {
                    controller->setAttitudeSetpointAxis(2, cmd.setpointYaw);
                }
                else
                {
                    LOG_ERR("CMD_SET_SETPOINT_YAW: Controller pointer not provided.");
                }
                break;
            }

            case CMD_SET_SETPOINT_THROTTLE:
            {
                LOG_DBG("Processing CMD_SET_SETPOINT_THROTTLE: throttle=%.3f", cmd.value);
                if (controller != nullptr)
                {
                    controller->setThrottleSetpoint(cmd.value);
                }
                else
                {
                    LOG_ERR("CMD_SET_SETPOINT_THROTTLE: Controller pointer not provided.");
                }
                break;
            }

            // ─────────────────────────────────────────────────────────────────
            // Config Update Commands (pushed by observers)
            // ─────────────────────────────────────────────────────────────────
            case CMD_UPDATE_RATE_ROLL_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_RATE_ROLL_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_RATE_ROLL_PREFIX);
                    controller->setRatePIDConfig(RATE_ROLL_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_RATE_PITCH_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_RATE_PITCH_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_RATE_PITCH_PREFIX);
                    controller->setRatePIDConfig(RATE_PITCH_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_RATE_YAW_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_RATE_YAW_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_RATE_YAW_PREFIX);
                    controller->setRatePIDConfig(RATE_YAW_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_RATE_OUT_ALPHA:
            {
                LOG_DBG("Processing CMD_UPDATE_RATE_OUT_ALPHA");
                if (controller != nullptr)
                {
                    float alpha = ConfigRegistry::instance().get<float>(CONFIG_KEY_RATE_OUT_LP_ALPHA);
                    controller->setRateOutputAlpha(alpha);
                }
                break;
            }

            case CMD_UPDATE_ATT_ROLL_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_ATT_ROLL_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_ATT_ROLL_PREFIX);
                    controller->setAttitudePIDConfig(ATTITUDE_ROLL_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_ATT_PITCH_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_ATT_PITCH_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_ATT_PITCH_PREFIX);
                    controller->setAttitudePIDConfig(ATTITUDE_PITCH_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_ATT_YAW_PID:
            {
                LOG_DBG("Processing CMD_UPDATE_ATT_YAW_PID");
                if (controller != nullptr)
                {
                    PIDConfig cfg = ConfigHelpers::buildPIDConfig(CONFIG_KEY_ATT_YAW_PREFIX);
                    controller->setAttitudePIDConfig(ATTITUDE_YAW_LOOP, cfg);
                }
                break;
            }

            case CMD_UPDATE_ATT_DEADBAND:
            {
                LOG_DBG("Processing CMD_UPDATE_ATT_DEADBAND");
                if (controller != nullptr)
                {
                    float deadband = ConfigRegistry::instance().get<float>(CONFIG_KEY_ATT_DEADBAND_RAD);
                    controller->setAttitudeDeadband(deadband);
                }
                break;
            }

            case CMD_UPDATE_MIXER:
            {
                LOG_DBG("Processing CMD_UPDATE_MIXER");
                ControlMixer::reloadConfig();
                break;
            }

            default:
            {
                LOG_WARN("Received unknown or unhandled command type: %d", cmd.type);
                break;
            }
        } // end switch
    } // end while
}

void CommandSystem::finishCalibration(ArduFliteController* controller,
                                      arduflite::estimation::InertialSubsystem* imu)
{
    using Outcome = arduflite::estimation::InertialSubsystem::CalibrationOutcome;
    if (imu == nullptr || controller == nullptr) { return; }

    const Outcome outcome = imu->pollCalibration();
    switch (outcome.state)
    {
        case Outcome::State::Running:
            return;

        case Outcome::State::Applied:
            LOG_INF("IMU calibration complete. Gyro bias %.2f, %.2f, %.2f deg/s; "
                    "accel offset %.3f, %.3f, %.3f g.",
                    outcome.offsets.gyro_dps.x, outcome.offsets.gyro_dps.y, outcome.offsets.gyro_dps.z,
                    outcome.offsets.accel_g.x, outcome.offsets.accel_g.y, outcome.offsets.accel_g.z);
            if (!outcome.stored)
            {
                LOG_ERR("IMU calibration NOT saved - it applies until reboot only.");
            }
            break;

        case Outcome::State::Failed:
            switch (outcome.error)
            {
                case arduflite::Status::Timeout:
                    LOG_ERR("IMU calibration abandoned: the IMU is not sampling.");
                    break;
                case arduflite::Status::IoError:
                    LOG_ERR("IMU calibration failed: too few good IMU readings. Check the IMU.");
                    break;
                case arduflite::Status::OutOfRange:
                    LOG_ERR("IMU calibration rejected: readings out of range (imu.expected_g, "
                            "imu.gravity_tol_g, imu.gyro_bias_max_dps). Keep the aircraft level "
                            "and still and try again.");
                    break;
                default:
                    LOG_ERR("IMU calibration failed: %s.", arduflite::toString(outcome.error));
                    break;
            }
            break;
    }

    controller->resumeTasks();
    calibrating_ = false;
}
