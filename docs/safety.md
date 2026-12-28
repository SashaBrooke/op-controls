# Safety Design

How the firmware detects problems, stops the motors and tells the client.

> **Status:** the decision logic has host tests. The interrupt, watchdog, task
> priorities and motor output behaviour have **not been verified on hardware**.

## Principles

1. **Stop first, report second.** Motors are stopped by whoever detects a
   problem, or as close to them as possible. Reporting never blocks control.
2. **Watch from the other core.** A stalled task cannot report itself, so the
   control loop (core 1) and the health manager (core 0) watch each other.
3. **One owner of the fault state.** Only the health manager records faults.
   Everyone else reads them.
4. **Nothing raised is silently dropped.** A fault that clears before it can be
   sent is still reported as "raised".

## Components

| Component | File (under `src/`) | Runs in | Job |
|---|---|---|---|
| Sensor module | `controls/sensor_module.c` | Control task, core 1 | Encoder read failures |
| Limit module | `controls/limit_module.c` | Control task, core 1 | Limit switch faults |
| Homing module | `controls/homing_module.c` | Control task, core 1 | Finds the limits, `HOMING_FAILED` warnings |
| Gimbal state sync task | `tasks/gimbal_state_sync_task.c` | Core 0, priority 3 | Applies homing results to the gimbal state |
| Control task | `tasks/control_task.c` | Core 1, priority 6 | Stops all axes on any fault it can see |
| Health manager | `tasks/health_manager_task.c` | Core 0, priority 6 | Records faults, disarms, sends reports |
| Health monitor | `health/health_monitor.c` | Called by others | Holds the fault state |
| Stall detection | `health/stall_detection.c` | Interrupt (core 0) and control task (core 1) | All stall rules |
| Motor watchdog | `health/motor_watchdog.c` | Core 0 timer interrupt and chip watchdog | Stops motors if the control task stops |
| Link monitor | `comms/link_monitor.c` | Health manager, core 0 | Host link loss |

```mermaid
flowchart LR
    subgraph core1 [Core 1]
        CT[Control task<br/>sensor, limit, health stall]
    end
    subgraph core0 [Core 0]
        ISR[Watchdog timer interrupt]
        HM[Health manager]
        COMMS[Comms tasks]
    end
    CT -- fault events --> Q[(Fault queue, 32)]
    ISR -- control stall --> Q
    Q --> HM
    HM -- set FREE --> CT
    HM -- heartbeat --> CT
    CT -- feed --> ISR
    HM -- FaultReport --> COMMS
    ISR -- zero PWM --> M[Motor]
    CT -- PWM --> M
```

## Warnings and faults

Defined in `lib/op-comms/intcomm.proto`. Each value is a **bit position** in a
32-bit mask. Warnings and faults have separate masks.

- A **warning** never disarms and never blocks arming.
- A **fault** disarms and blocks arming while it is active.

| `FaultBit` | Raised when | Raised by | Gimbal modes | Clears when |
|---|---|---|---|---|
| `PAN_LOWER_LIMIT`, `PAN_UPPER_LIMIT` | A limit switch is pressed, in any mode. The only exception is the switch a homing run is seeking or clearing. See [Limit switches](#limit-switches) | Limit module | Any | FREE: the switch released for 20 ms. Armed or homing: latched until `FREE`, then as FREE (stays while pressed) |
| `TILT_LOWER_LIMIT`, `TILT_UPPER_LIMIT` | As above (only with `TILT_AXIS_PRESENT`) | Limit module | Any | As above |
| `PAN_ENCODER_FAIL` | An encoder read fails | Sensor module | Any | A read succeeds |
| `TILT_ENCODER_FAIL` | As above (only with `TILT_AXIS_PRESENT`) | Sensor module | Any | A read succeeds |
| `HEALTH_MANAGER_STALL` | No health manager heartbeat for 100 ms | Control task | Armed, homing | Gimbal is `FREE` |
| `CONTROL_LOOP_STALL` | No control loop progress for 50 ms | Watchdog interrupt | Any | The loop resumes |
| `COMMS_LINK_LOST` | Host link down for 100 ms, including no host since boot | Link monitor | Any | The link is up |

| `WarningBit` | Raised when | Raised by | Clears when |
|---|---|---|---|
| `WATCHDOG_REBOOT` | The chip was reset by the hardware watchdog | Startup | Next boot that is not a watchdog reset |
| `COMMS_LINK_DOWN` | Host link down for 50 ms | Link monitor | The link is up |
| `PAN_HOMING_FAILED`, `TILT_HOMING_FAILED` | Homing timed out (30 s) or found an invalid range | Homing module | The next homing run starts |

The other `WarningBit` values (magnet strength, encoder read retry) are defined
but **nothing raises them yet**.

## Limit switches

The switches are the last line of defence against mechanical damage, so a
pressed switch is a fault in every mode. **The one exception: during a homing
run, the switch the current phase is seeking or clearing.** Reaching it is the
point of the phase, and clearing it means moving off it while it is still
pressed.

| Situation | Pressed switch |
|---|---|
| FREE | Fault at once; clears once released for 20 ms (`LIMIT_RELEASE_DEBOUNCE_US`). Not latched: it follows the switch |
| Armed | Fault, latched while armed; it disarms the gimbal, then the FREE rule applies, so it stays active while still pressed |
| Homing, `SEEK_LOWER` / `CLEAR_LOWER` | Lower allowed (the exception); upper is a fault |
| Homing, `SEEK_UPPER` / `CLEAR_UPPER` | Upper allowed (the exception); lower is a fault |
| Homing, `SEEK_MIDDLE` / `DONE` / `IDLE` / `FAILED` | Either is a fault (no switch is expected) |
| Both pressed | Always a fault |

- **A press is acted on immediately in every mode:** the drive is cut in the
  same control cycle. Only the clearing in FREE waits, so a switch bouncing as
  it opens doesn't flicker the fault.
- **`GIMBAL_HOME` and `GIMBAL_ARM` are refused while any fault is active,** so
  neither can start on a switch. Move the axis off by hand first. Every homing
  run therefore starts mid-travel. If the motor or encoder direction is
  reversed, the first seek runs to the *upper* switch, which faults and stops
  it, rather than driving further into a stop it started on.
- **In FREE the limit faults show the switch states directly,** which is a
  quick bench check: press each switch and watch its fault come and go. While
  homing or armed they show only switches that are faults by the table above.

Implemented in `controls/limit_module.c` (rules documented in
`limit_module.h`); unit tested by `test_limit_module`.

## Stopping the motors

There are four layers. Each covers a failure of the one before.

1. **Control task stops itself.** It checks every axis before driving any. A
   fault it can see (limit, encoder, health manager stall, or a stall latched by
   the watchdog) sets PWM to zero on all axes in the same loop.
2. **Health manager disarms.** For any fault event it sets the gimbal to `FREE`
   through the control command mailbox. This is how faults from outside the
   control task reach the motors.
3. **Timer interrupt.** Zeroes PWM if the control task stops feeding it.
4. **Hardware watchdog.** Reboots the chip if the control task stays stopped.

The stack overflow hook also zeroes PWM before halting.

### Control task stall timeline

| Time since last loop | What happens |
|---|---|
| About 50-60 ms | Interrupt zeroes PWM and raises `CONTROL_LOOP_STALL`. Health manager disarms and reports it |
| Resumes before 100 ms | Interrupt clears the fault. The control task will not drive until it sees `FREE` |
| 100 ms | Chip reboots. The report sent above may or may not have left over USB |
| After reboot | Gimbal is `FREE`, soft limits unset, `WATCHDOG_REBOOT` warning set |

If the interrupt could not run during a stall (core 0 had interrupts disabled),
the control task notices the gap when it resumes and asks the interrupt to
report it. It is reported as raised, not active.

### Health manager stall

The control task stops driving and raises `HEALTH_MANAGER_STALL`. Nothing can
disarm or send a report until the health manager runs again, so the gimbal
still reads as armed until then, with the motors off.

### Saving the configuration

`CONFIG_SAVE` is only accepted in `FREE`. Writing flash pauses both cores, so
for the duration of the write the hardware watchdog is raised to 1 s and the
pause is not counted as a stall. Nothing saves the configuration automatically:
a reboot loses unsaved parameters.

## Arming

`GIMBAL_ARM` is checked in this order:

| Check | Ack code if it fails |
|---|---|
| No fault is active | `FAULTS_ACTIVE` |
| Both pan soft limits are set | `UNSET_LIMITS` |
| Current position is within them | `OUT_OF_LIMITS` |

It is also refused (`HOMING_ACTIVE`) while homing. Every axis that is present
(see [Tilt](#tilt)) needs
its limits set and must be within them; an axis that is not present stays
`FREE` and is ignored.

A pressed limit switch is an active fault (see [Limit switches](#limit-switches)),
so arming is refused while the axis is on a switch, including just after a
limit fault has disarmed it. An encoder fault blocks arming for as long as
the encoder keeps failing.

Soft limits are only set by a successful homing run. A continuous axis (full
slip ring) gets `GIMBAL_360_ROM` limits, which count as set.

## Homing

`GIMBAL_HOME` homes every present axis at once. It is only accepted in `FREE`
with no fault active: otherwise `HOMING_ACTIVE` (a run is already going; it is
not restarted), `FAULTS_ACTIVE`, or `OPERATION_FAILED` (armed). It clears every
axis's limits, so a run that fails leaves arming blocked, then sets the gimbal
to `HOMING`.

| Phase | Motion | Ends when | Switch that faults |
|---|---|---|---|
| `SEEK_LOWER` | Down at fixed speed | Lower switch trips, or a full turn without one | Upper |
| `CLEAR_LOWER` | Up at fixed speed | Lower switch released for 20 ms | Upper |
| `SEEK_UPPER` | Up at fixed speed | Upper switch trips | Lower |
| `CLEAR_UPPER` | Trapezoidal, towards the middle | Upper switch released for 20 ms | Lower |
| `SEEK_MIDDLE` | Trapezoidal to the middle, then holds it | Every homing axis has been within 3.5 deg of its middle for 500 ms at the same time | Either |
| `DONE` | Holds the middle (drive on) | The gimbal goes `FREE` (immediately after) | Either |
| `FAILED` | Drive off | Next run | Either |

- **Fixed speed** is reached with limited acceleration (the rising ramp of a
  trapezoid), and the target never leads the axis by more than 10 deg, so a
  jam does not wind up a big jump.
- **A switch trip stops the axis at once** (no ramp down): it is held at the
  angle where the switch tripped, drive on, for 200 ms, so any coast past the
  switch is pulled back. Then it moves off. Unexpected switches (faults) and
  failed runs turn the drive off instead: a fault can mean the direction is
  wrong, and holding would then push further.
- **Starting on a switch is refused,** and the "Switch that faults" column
  above is the homing part of the full rules in
  [Limit switches](#limit-switches). Move the axis off a switch by hand before
  homing.
- **Continuous axes:** turning more than 370 deg while seeking lower means there
  are no switches. The axis ramps to a stop, holds there, and finishes with
  `GIMBAL_360_ROM` limits.
- **Finishing together:** an axis that reaches its middle holds it with the
  drive on and waits. Once every homing axis has been settled (within 3.5 deg,
  as on `main`) for 500 ms at the same time, the control task moves them all
  to `DONE` in one cycle. An axis pushed off its middle starts its 500 ms
  again. An axis
  that is waiting cannot time out; only the one still homing can.
- **Results are applied only at the end, all together**: when every present
  axis is `DONE`, the state sync task sets every axis's hardware limits (where
  the switches tripped), soft limits (5 deg inside them) and setpoint (the
  middle) and returns the gimbal to `FREE`, in one mutex hold. Nothing is set
  before that, so there is never a partly set result to roll back. In `FREE`
  the drive is off and the axes stay where they are.
- **Failures** (`FAILED`, with the `HOMING_FAILED` warning): run longer than
  30 s, switches under 20 deg apart, a switch still pressed after clearing
  30 deg, or a full turn up from the lower switch without finding the upper.
  Each axis has its own warning (`PAN_HOMING_FAILED`, `TILT_HOMING_FAILED`)
  and phase. One axis failing returns the gimbal to `FREE` with no limits set
  on any axis, which aborts the others (their phase goes back to `IDLE`). It
  is a warning, not a fault, because unset limits already block arming.
- **Faults** stop the drive and disarm, which aborts the run (phase back to
  `IDLE`). So does `GIMBAL_FREE`.

The control task (core 1) never takes the gimbal mutex. It queues a
`homing_event_t` on each phase change (retrying without blocking if the queue
is full), and the gimbal state sync task (core 0) applies it under the mutex,
including the return to `FREE` at the end of a run. Events from an earlier run
(an older `homing_seq`) are ignored. Both axes' phases are streamed as
`GimbalStatus` on every change and at the stream rate.

Positions and limits are kept in raw encoder counts internally and converted to
degrees at the protocol boundary (`sensors/axis_encoder.c`), so `GIMBAL_READ`
reports soft limits, hardware limits, setpoints and angles in degrees. `-1`
means unset and `-2` continuous.

## Tilt

Tilt is written but not fitted. `TILT_AXIS_PRESENT` (default `0`, in
`hardware_configuration.h`) guards everything that differs for a pan-only
gimbal:

- tilt pin setup, encoder setup and reads, switch reads and motor output
  (`#if TILT_AXIS_PRESENT`);
- `gimbal_axis_present()`, the only place the rest of the firmware asks. An
  axis that is not present stays `FREE`, is not homed or reported, needs no
  limits to arm, and rejects axis commands with `INVALID_DATA`.

To go dual-axis, define the `TILT_*` pins (the build stops with an error until
they are), then delete the flag and its `#if` blocks. The host tests build
`test_command` and `test_gimbal_homing` both ways.

## Motion and tracking

In `ARMED`, each axis follows its setpoint through the motion planner
(`controls/motion_module.c`, `controls/motion_profile.c`):

- **Moving targets:** `SetpointCommand.velocity` (deg/s, optional) makes the
  target move. The firmware moves it on at that velocity from when the control
  task first sees it, so the gimbal follows smoothly between updates (expected
  at 30 Hz or more from the tracker). Leaving `velocity` out gives a still
  target, the same as before.
- **Stale targets:** with no new setpoint for 250 ms
  (`TRACKING_TARGET_TIMEOUT_US`), the target stops where it had got to. A lost
  track or a quiet host never leaves the gimbal chasing it; a lost host link is
  a fault as before.
- **Planner:** each step aims for the target's velocity plus the fastest
  approach that can still stop on it, within `max_vel`, changing velocity by at
  most `max_accel`. For a still target this is the usual accelerate, cruise,
  decelerate shape, without overshoot.
- **Soft limits:** the target is clamped inside them, and velocity is limited
  so the axis can always stop before them at `max_accel`. A target moving out
  of range is followed until the axis has to brake, then it stops at the limit.
  The limit switches stay the last resort.
- **Feedforward:** the controller adds `Kv * planned velocity` to the PID
  output, so a moving target is followed without waiting for position error to
  build up. `Kv` defaults to 0 (no change). It is applied by the controller
  module after the PID, not inside it. The `PidInfo` stream reports both:
  `output` (PID only), `feedforward`, `total_output` (what drives the motor)
  and the planned `setpoint_velocity`.
- **Latency (not handled yet):** the target is timed from when it reaches the
  control task, not from when the camera saw it. See the NOTE in
  `motion_module.c`. For now the host can predict ahead by its own delay.

## Tuning

Everything below is per axis, set at runtime, and kept by `CONFIG_SAVE` (only
in `FREE`). Each `*Revert` command restores the saved values. `CONFIG_READ`
returns the saved values, `CONFIG_READ_ACTIVE` the values in use now
(including unsaved changes), in the same format.

| Setting | Units | Set with | Default |
|---|---|---|---|
| `kp`, `ki`, `kd`, `tau`, output and integrator limits | Raw counts | `PidSetCommand` | 0 gains, output +/-100 |
| `kv` (velocity feedforward) | Output per raw count/s | `PidSetCommand` | 0 |
| `max_vel`, `max_accel` (armed moves, tracking) | deg/s, deg/s^2 | `MotionSetCommand` | 350, 1050 |
| `homing_vel`, `homing_accel` | deg/s, deg/s^2 | `MotionSetCommand` | 45, 90 |

Motion limits must be above zero. New homing speeds apply from the next run,
never part way through one. The other homing settings (timeout, offsets,
settle) are compile-time, in `software_configuration.h`.

A config saved before a layout change (such as adding these settings) fails
its checksum on boot and loads the defaults, so re-enter and save after
flashing.

## Reporting

### Event delivery

- A detector sends an event only when its mask changes.
- It marks the event as sent only once it is queued. If the queue is full it
  tries again, without blocking.
- Each event carries the faults active now and those raised since the last sent
  event. Either one disarms.

### To the client

| Message | When | Contents |
|---|---|---|
| `FaultReport` (stream) | On change and every second, even with streaming off | Active and raised masks for warnings and faults |
| `HealthStateData` | Reply to `HEALTH_READ` | Active warnings and faults |

"Raised" means active at any point since the last report. It resets only once a
report is queued for transmit, and nothing is queued while the host link is down.

### Host link

The link is up while `comms_transport_is_up()` says so. Over USB that means the
host has enumerated the device **and** has the serial port open (DTR set), so a
closed or crashed host program counts as down, not just a pulled cable. A host
program that opens the port without setting DTR is never seen as connected.

Debug outputs show this without a host: GPIO 20 is high while the link is up
(DTR), GPIO 19 while the board is enumerated, and GPIO 17 while any fault is
active. So closing the TUI drops GPIO 20 at once and raises GPIO 17 about
100 ms later (`COMMS_LINK_LOST`), even though no report can be sent.

The link monitor is stepped by the health manager every 10 ms, so it keeps
working if the comms tasks hang. Timing starts at boot, so powering up with no
host raises `COMMS_LINK_LOST`, and the first report after a host connects shows
both link bits as raised.

The comms tasks only use `comms/transport.h`. To add a transport (UART, say),
implement that header in a new `comms/transport_<name>.c` and select it with the
`COMMS_TRANSPORT` CMake option.

The repeat means a lost report does not leave the client with stale **active**
masks for more than about a second. Bits that were only **raised** in a lost
report are not repeated.

## Settings

| Setting | Value | Where |
|---|---|---|
| `FAULT_QUEUE_LEN` | 32 | `task_manager.h` |
| `HEALTH_MANAGER_PERIOD_MS` | 10 | `software_configuration.h` |
| `HEALTH_HEARTBEAT_TIMEOUT_US` | 100 ms | `software_configuration.h` |
| `HEALTH_REPORT_PERIOD_MS` | 1000 | `software_configuration.h` |
| `LINK_DOWN_WARNING_US` | 50 ms | `software_configuration.h` |
| `LINK_LOST_FAULT_US` | 100 ms | `software_configuration.h` |
| `MOTOR_WATCHDOG_PERIOD_MS` | 10 | `software_configuration.h` |
| `CONTROL_STALL_TIMEOUT_US` | 50 ms | `software_configuration.h` |
| `HOMING_*` | Timeout 30 s, speed 45 deg/s, others as above | `software_configuration.h` |
| `MOTION_*` | Default armed limits 350 deg/s, 1050 deg/s^2 (tunable, see [Tuning](#tuning)) | `software_configuration.h` |
| `TRACKING_TARGET_TIMEOUT_US` | 250 ms | `software_configuration.h` |
| `HARDWARE_WATCHDOG_TIMEOUT_MS` | 100 | `software_configuration.h` |
| `FLASH_WATCHDOG_TIMEOUT_MS` | 1000 | `software_configuration.h` |

The control loop runs at 1 kHz, so 50 ms is 50 missed loops.

## Known limitations

- **Debugger:** a breakpoint pauses the timer interrupt and watchdog, but PWM
  keeps running. Do not halt the chip with a motor powered.
- **Health manager stall while `FREE`** raises nothing. It is detected once the
  gimbal is armed.
- **Nothing reboots a stalled health manager.** The motors are stopped, but
  reporting is down until it recovers or the board is reset.
- **The hardware watchdog only follows the control task.**
- **Driver behaviour on reset** (PWM pin low while the chip restarts) is assumed
  and needs checking.

## Testing

Host tests (`./autobuild.sh --test`):

| Test | Covers |
|---|---|
| `test_limit_module` | When limit faults are raised, latched, cleared and resent, including each homing phase |
| `test_homing_module` | Homing phases against a simulated axis: limits, continuous axes, timeouts and other failures, aborts |
| `test_gimbal_homing` | Applying homing results to the gimbal state |
| `test_sensor_module` | Encoder faults and faults that clear before being sent |
| `test_stall_detection` | Both stall detectors and the missed stall rule |
| `test_health_monitor` | Disarm decision, raised/active masks, repeat rate |
| `test_link_monitor` | Link warning and fault timing, clearing, and losses that end before being sent |
| `test_command` | Arming rejected with faults active or while homing, homing start rules, health read, tuning commands, moving setpoints |
| `test_motion_profile`, `test_motion_module` | Planner: no overshoot, tracking a moving target, stale targets, stopping at soft limits |
| `test_fault_report` | `FaultReport` encoding |
| `test_stream` | Telemetry messages: units, unset markers, PID output before and after feedforward |

Not covered by host tests: the health manager task's disarm action, the control
task, the timer interrupt and the hardware watchdog.

### Bench checks

Do these with the motor unloaded. The checks that need the gimbal armed need a
successful homing run first.

1. Add a one-off `busy_wait_ms(70)` to the control loop. `CONTROL_LOOP_STALL`
   is reported, with no reboot.
2. Make it 300 ms. The board reboots, and reports show the `WATCHDOG_REBOOT`
   warning.
3. Send `CONFIG_SAVE` repeatedly. No fault and no reboot.
4. While armed, stall the health manager task. PWM drops to zero.
5. While armed, press a limit switch. The motor stops, the gimbal goes `FREE`
   and the fault is reported.
6. While armed, unplug the encoder. Same result, and arming is refused until it
   reads again.
7. While armed, close the host program. Within about 100 ms the gimbal goes
   `FREE`, and on reconnecting the report shows `COMMS_LINK_DOWN` and
   `COMMS_LINK_LOST` as raised.
8. Briefly re-plug the USB cable while idle. Check that it does not raise more
   than expected for how long it was out.
9. Home. Every phase is streamed in order, the axis stops at each switch
   without overrunning it, settles in the middle and goes `FREE`.
   `GIMBAL_READ` shows the limits.
10. Home with the motor or switch leads swapped. The opposite switch faults
    and the gimbal goes `FREE`.
11. In FREE, press each switch by hand: its limit fault is active while
    pressed and clears about 20 ms after release. Home while resting on either
    switch: refused with `FAULTS_ACTIVE`.
12. Home with the axis held still. After 30 s, `FAILED` and `PAN_HOMING_FAILED`.

## Adding a warning or fault

1. Add the value to `WarningBit` or `FaultBit` in `intcomm.proto`, numbered
   next in sequence (0-31), and regenerate both sides of the project.
2. Raise it from a module that follows the pattern in `sensor_module.c`: track
   what has been sent and what is unsent, and mark it sent only after the queue
   accepts it.
3. Give each independent reporter its own `fault_source_e` value or axis, or
   one will overwrite the other in the health monitor.
4. Add a host test.
