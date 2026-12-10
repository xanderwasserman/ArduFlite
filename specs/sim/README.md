# ArduFlite SITL — Software-in-the-loop simulation

**Status:** Draft, for review · **Date:** 2026-12-06 · **Baseline:** `feature/hal-refactor` @ `3bcf67a`

The real flight firmware — estimator, both control loops, mixer, flight-state
logic, failsafe, MAVLink — flying a simulated aircraft on a laptop, in closed
loop, with a 3D view. A local development tool: flown by hand to try things,
and run as scripted scenarios to verify a change before it goes to the bench. It
does not run in CI.

**Sequencing.** Phase S0 (a prototype outside the firmware) can start at any
time. Phase S1 refactors flight code — the controller's loop bodies, the command
queue, the application composition — so it starts **after the maiden flight**
of the HAL firmware, keeping that flight's comparison against the pre-refactor
logs clean, and is followed by a bench re-check before the next flight.

---

## Why

`tests/host_sim` already runs the estimator, both control loops and the mixer on
a host, but **open loop**: surface commands go nowhere, so nothing shows whether
the aircraft actually flies. A simulator closes that loop.

What it gives:

- **The whole firmware flying.** ATTITUDE and RATE mode holding attitude,
  recovering from upsets, and switching between each other and MANUAL.
- **The dangerous paths, repeatedly and safely.** Failsafe spiral descent, IMU
  dropout with runtime recovery and the 1 s re-engagement (ADR-071), arming
  refusals, launch and landing detection, throttle cut.
- **Tuning experiments** with PID gains, `mix.*` and the yaw integrator: what a
  change does, and whether it destabilises the loops. The sim flies stock
  models, so gains tuned on one are a starting point for a real aircraft, not
  its answer.
- **Scenario checks during development.** "Launch, hold level 10 s, bank 30°,
  enter failsafe" with pass/fail limits, run locally before a change goes to
  the bench. A change that makes the aircraft fly worse fails a scenario, the
  way the FL001 log replay catches estimator regressions.
- **QGroundControl at no extra cost.** The MAVLink endpoint already exists; QGC
  shows the simulated aircraft's HUD, map position and parameters, and tunes it.
- **Determinism.** Lockstep timing (below) makes every run with the same inputs
  identical, which is what lets a scenario be a test.

What it cannot do:

- Sensor noise and vibration on the real airframe, servo linkage and travel,
  real aerodynamics, or an IMU mounted wrongly on the real aircraft. The sim
  models what we tell it to.
- Tune a particular aircraft. The models are stock ones, chosen to exercise the
  firmware, not to match any airframe.
- Replace the bench checklists or the maiden flight. It makes the first flight
  less risky; it does not stand in for it.

---

## Decisions

| # | Decision | Recommendation | Why |
|---|---|---|---|
| D1 | Flight dynamics model | **JSBSim**, not our own physics | The open-source FDM ArduPilot's SITL uses; validated 6-DOF aerodynamics with RC-scale aircraft models. Credible fixed-wing aerodynamics of our own would be far more work and less trustworthy |
| D2 | How JSBSim is attached | **A separate process over a local socket**, never linked | JSBSim is LGPL-2.1. Keeping it out of our binaries keeps licensing simple and the firmware untouched. ArduPilot does the same |
| D3 | Timing | **Lockstep, not real time.** The sim advances in fixed steps and runs the firmware's loops in their real order each step | Deterministic, as fast as the host allows, and pausable. Real time is a viewing mode on top (pace the steps to the wall clock) |
| D4 | Aircraft models | **Stock models, not a particular airframe:** an RC trainer (conventional tail) as the default, and a flying wing for the delta mixer. Each sim aircraft has its own parameter file (gains, `mix.*`, servo setup), as each real aircraft does | ArduFlite flies many aircraft with tuning; the sim checks the firmware, not one aircraft's gains. Two layouts keep the firmware from quietly depending on one |
| D5 | Where the code lives | **`sim/` at the repository root** | arduino-cli compiles the sketch root and `src/` only, so nothing in `sim/` can reach the firmware. The host platform in `tests/unit/hal_host/` is reused, not copied |
| D6 | Pilot input | **The Radiomaster Pocket over USB**, in EdgeTX's "USB Joystick (HID)" mode; otherwise any gamepad, or a script | The same sticks and switches you fly with, through the real RC mapping |
| D7 | 3D view | **FlightGear**, fed by JSBSim's FlightGear output | Free, runs on macOS, and renders without simulating: JSBSim stays the single source of truth |
| D8 | Where scenarios run | **Locally only, never in CI.** `./tests/run_tests.sh --sitl` runs them as a verification step during development | CI stays fast and free of JSBSim; unit tests and `host_sim` remain its job. Slower than the unit tests, so a plain `run_tests.sh` skips them |

---

## Architecture

```
 ┌──────────────── JSBSim (process) ────────────────┐
 │ aircraft model, atmosphere, ground               │──UDP──▶ FlightGear (3D view, optional)
 └───────────────▲───────────────────┬──────────────┘
      surfaces,  │                   │  state: attitude, rates,
      throttle   │   local socket    │  accelerations, airspeed,
                 │   (lockstep)      ▼  position, altitude
 ┌──────────────── arduflite_sitl (process, sim/) ──────────────────┐
 │  SimBoard (host HAL)                                             │
 │    SimImu / SimBaro ── sensor models (frame, noise, bias, rate)  │
 │    SimActuatorBank ─── servo model (throw, slew, invert, trim)   │
 │    SimRcLink ───────── joystick / script → CRSF channel values   │
 │    VirtualClock, LockstepScheduler, host Mutex/stores            │
 │                                                                  │
 │  FlightApp (the firmware's own composition, shared — see S1)     │
 │    InertialSubsystem → controller loops → AirframeMixer          │
 │    CommandSystem, StateManagement, ControlMixer, RcMapper        │
 │    MavlinkEndpoint ─────────────────────────────────UDP──▶ QGC   │
 │    flash log → MemoryLogStore → CSV file                         │
 └──────────────────────────────────────────────────────────────────┘
```

### The host board

`SimBoard` is to the SITL what `Board` is to the firmware: the composition root
that hands out `device::` and `hal::` implementations. Everything above it is
the firmware's own code, unmodified.

- **Sensors** implement the same role interfaces as the real drivers
  (`device::Sensor` with `Accelerometer`, `Gyroscope`, `Barometer`).
  - The accelerometer reports **specific force** (the FDM's body acceleration
    minus gravity), not acceleration; the gyroscope reports body rates; the
    barometer reports pressure from altitude (ISA).
  - Readings are produced in the **part's own mounting frame**, by applying the
    inverse of the board descriptor's axis map. The firmware's real
    `AxisTransform` then has to undo it, so a wrong map shows up as an aircraft
    that diverges in the sim.
  - Each part declares its real `nativeRate_hz()`, so decimation and staleness
    behave as on the aircraft. Noise, bias and bias drift are configurable per
    run, off by default for tests.
  - Faults can be injected per part: stop answering, return zeros, lose
    configuration (exercising `ConfigurationCheck` and `recover()`).
- **Actuators** implement `device::ActuatorBank`. Each channel turns the
  firmware's command into a surface deflection through the aircraft's real
  servo configuration (neutral, deflection, invert, pulse limits), then applies
  a servo slew limit before handing it to JSBSim.
- **RC link** implements `device::RcLink`: channel values in microseconds,
  link quality, and failsafe. The input source is a joystick (via SDL2), a
  script, or nothing (to test failsafe). Turning the link off is how a scenario
  triggers failsafe.
- **Platform:** `VirtualClock` and the host mutexes and stores from
  `tests/unit/hal_host/`, plus a new `LockstepScheduler` (below).

### Lockstep timing

The step is the inner loop's period, 2 ms. Each step, in the firmware's order:

1. JSBSim advances 2 ms (at its own integration rate, e.g. 4 × 500 µs).
2. The sensor models read JSBSim's new state into their caches.
3. The inertial tick runs (`InertialSubsystem::tick`), 500 Hz.
4. The inner loop step runs, 500 Hz; the outer loop step every fifth step, 100 Hz.
5. The main-loop step runs (commands, flight state, telemetry publish).
6. Background services due this step run: MAVLink, flash log, RC link poll.
7. Actuator outputs go to JSBSim for the next step.

The `VirtualClock` advances by exactly one step; nothing reads wall time. A
real-time mode sleeps between steps to match the wall clock, for flying by hand
and for the 3D view. Faster-than-real-time is the default for tests.

`LockstepScheduler` implements `hal::Scheduler` without threads: `spawn()`
registers a task's step function and rate instead of starting a thread. That
needs every periodic task to expose a step function — S1.

### JSBSim interface

JSBSim runs as `JSBSim --script=… --suspend` with a socket input, and is
stepped by command: set the control properties (`fcs/aileron-cmd-norm`,
`fcs/elevator-cmd-norm`, `fcs/rudder-cmd-norm`, `fcs/throttle-cmd-norm`), iterate
one step, read the state properties (Euler angles and body rates, body
accelerations, airspeed, altitude, latitude/longitude). This is how ArduPilot's
SITL drives it. **S0 confirms the exact commands and the round-trip cost** at
500 Hz on a laptop; if the socket is too slow, the fallback is JSBSim's own
data output over UDP with a coarser lockstep, or linking the library into a
small separate bridge process (still not into our code).

### 3D view

JSBSim streams the aircraft's state to FlightGear over UDP (JSBSim's
`FLIGHTGEAR` output type), and FlightGear runs with its own flight model off,
only rendering what it is given. FlightGear never feeds anything back, so the
view cannot change the simulation. It is optional: headless runs, scenarios and
quick experiments skip it.

What it shows: the aircraft in the world from chase, cockpit or ground
viewpoints, surfaces moving, terrain and sky. With QGC alongside for the HUD,
map track and parameters, that is the full ground-station picture.

`tools/visualisation` (the old attitude viewer) can also be pointed at the SITL's
MAVLink `ATTITUDE` stream for a quick attitude-only view, but FlightGear is the
3D view this plan provides.

---

## Scenario tests

A scenario is a script of timed actions and checks, run headless and lockstep:

```
scenario  failsafe_spiral
aircraft  trainer
start     airborne  alt=100m  airspeed=14m/s  mode=ATTITUDE  armed
at 2s     sticks  roll=0 pitch=0 throttle=0.6
at 10s    rc_link off
expect    from 10.5s  throttle_cut
expect    from 12s    roll_deg in [failsafe.bank_deg ± 3]
expect    from 12s    pitch_deg in [failsafe.pitch_deg ± 3]
at 30s    rc_link on
expect    from 31s    mode == ATTITUDE
```

Written as data, parsed by the SITL, and run by GoogleTest so each scenario is
one test with a readable failure. `aircraft` names the model and, with it, the
parameter file the firmware boots with. The first set, on the trainer unless
stated:

| Scenario | Checks |
|---|---|
| Level hold, ATTITUDE | roll and pitch within ±2° for 30 s, no oscillation |
| Bank and return, ATTITUDE | 30° bank reached within 1.5 s, overshoot < 5°, back to level |
| Rate hold, RATE | commanded roll rate tracked within 10 % |
| Upset recovery | from 60° bank and 20° nose-down, level within 3 s |
| MANUAL passthrough | surfaces follow sticks; no controller output |
| Failsafe | throttle cut, configured bank and pitch, recovery on link return |
| IMU fault, ADR-071 | MANUAL within 0.1 s; mode back only after 1 s healthy; no false launch |
| Hand launch | INFLIGHT on a throw only when armed; not on handling while disarmed |
| Landing | LANDED after 2 s stable on the ground |
| Arming refusals | refused with throttle up, IMU unhealthy, low link quality |
| Flying wing | level hold and bank and return on the flying-wing model: the delta mixer responds with the right signs |

Each scenario also writes the firmware's own flash-log CSV, so a failing run can
be plotted with the same tools as a real flight.

---

## Firmware changes required (S1)

The SITL must run the firmware's own composition, not a parallel copy — a copy
would drift, and then the sim tests something that does not fly. Three pieces of
flight code are tied to FreeRTOS or to the Arduino entry point today:

1. **`ArduFliteController`'s loops live inside its two task functions**
   (`OuterLoopTask`, `InnerLoopTask`). Their bodies become
   `outerLoopStep(now)` and `innerLoopStep(now)`; the tasks call them, and so
   does the `LockstepScheduler`. Behaviour unchanged; the pause handling, stats
   and watchdog feed stay in the task wrappers.
2. **`CommandSystem` uses a FreeRTOS queue.** A `hal::Queue` (bounded,
   non-blocking push, like the current behaviour) with an ESP32 implementation
   over the FreeRTOS queue and a host one for the SITL and unit tests.
3. **The application composition is in `ArdufliteApp.cpp`**, which is Arduino-
   and `Board`-specific, and `StateManagement` and `CommandSystem` reach its
   objects through `extern` globals. A portable `FlightApp` takes the wiring
   (which object gets which dependency) and the main-loop step; the firmware's
   `arduflite_init()`/`arduflite_loop()` and the SITL both use it, each with its
   own board. The `extern`s become injected dependencies.

Each is a flight-path change: host tests and `host_sim` must stay green, and the
bench checklist's loop-timing and mode checks are repeated before the next
flight.

---

## Phases

Each ends with host tests green and its own checks done.

### S0 — Prototype *(no firmware change; can start now)*

- Build JSBSim from a pinned release (CMake, host only), and confirm the
  stepping interface and its cost at 500 Hz.
- Fly a stock JSBSim RC trainer model in closed loop with the existing
  `host_sim` pieces (estimator, attitude and rate loops, mixer) — the loops
  `host_sim` already assembles, now with JSBSim behind them.

**Done when:** the prototype holds level and returns from a 30° bank, and the
step cost is measured.

### S1 — Firmware refactors *(after the maiden flight)*

The three changes above, each with host tests, and the existing firmware
behaviour unchanged (bench re-check of loop timing and modes).

**Done when:** firmware and `host_sim` both run through `FlightApp` and the loop
step functions, and the bench checks match the pre-S1 firmware.

### S2 — SITL proper

`SimBoard`, the sensor, actuator and RC models, `LockstepScheduler`, and the
`arduflite_sitl` executable running the full `FlightApp` against JSBSim,
headless, with MAVLink to QGC over UDP.

**Done when:** the aircraft takes off from a hand launch in the sim, flies all
three modes from a scripted input, and QGC connects and shows it.

### S3 — Interactive flying and the 3D view

- Real-time mode, joystick input (the Pocket in USB Joystick mode, or a
  gamepad), keyboard fallback. A per-joystick axis and switch map, so the
  Pocket's mode switch drives the firmware's mode channel.
- FlightGear wiring: JSBSim's FlightGear output, a launch script that starts
  JSBSim, the SITL, FlightGear and (optionally) QGC together, and documentation
  for installing FlightGear and the aircraft visual model on macOS.

**Done when:** you can fly the sim with the Pocket, watching it in FlightGear
and QGC, and switch modes from its switch.

### S4 — Scenarios as a local verification step

The scenario format, the runner, the flying-wing model and its parameter file,
and the first set above. `./tests/run_tests.sh --sitl` builds the SITL, finds
JSBSim, and runs them; the README's Testing section says when to (any change to
the estimator, controllers, mixer, flight state or failsafe, before the bench).

**Done when:** all first-set scenarios pass locally, and a deliberately detuned
gain or reversed axis map makes the right scenarios fail.

---

## Licences

- **JSBSim:** LGPL-2.1. Run as a separate process, never linked into ArduFlite.
- **FlightGear:** GPL-2.0. Run as a separate process; only receives UDP.
- **Aircraft models:** each JSBSim model carries its own licence; a model taken
  from another project (ArduPilot's are GPL-3.0) stays a separate data file
  loaded by JSBSim and is checked before it is committed. A model we write
  ourselves (the flying wing, if no suitable one exists) is ours.
- Nothing in `sim/` is compiled into the firmware (D5).

---

## Risks

| Risk | Mitigation |
|---|---|
| A sim that flies well gives false confidence | Explicit "cannot do" list; bench checklist and flights stay mandatory; the sim checks firmware logic, and gains are still tuned on the real aircraft |
| The SITL drifts from the firmware | It runs the firmware's own `FlightApp`, not a copy (S1) |
| Socket stepping too slow for 500 Hz lockstep | Measured in S0; fallbacks listed under JSBSim interface |
| S1 refactors change flight behaviour | After the maiden flight; host tests and bench re-check; behaviour-preserving extraction only |
| Scenarios not run because they are local | `--sitl` is one flag; the README's Testing section names the changes that call for it |
| Non-determinism creeping in (threads, wall time) | Lockstep scheduler with no threads; `--sitl` runs each scenario twice and compares the logs for bit-identical output |

## Open questions

1. **Which stock models:** S0 picks the trainer and looks for a flying wing with
   a licence we can use (otherwise we write a simple one), along with a visual
   model for each in FlightGear.
2. **FlightGear on this Mac:** FlightGear publishes macOS builds; S3 confirms one
   runs well on this Mac alongside the SITL and QGC.
