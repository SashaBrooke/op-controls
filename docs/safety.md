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
| `PAN_LOWER_LIMIT`, `PAN_UPPER_LIMIT` | A limit switch is pressed. While homing, only the switch opposite the one being sought | Limit module | Armed, homing | Gimbal is `FREE` |
| `TILT_LOWER_LIMIT`, `TILT_UPPER_LIMIT` | As above (no tilt switches yet) | Limit module | Armed, homing | Gimbal is `FREE` |
| `PAN_ENCODER_FAIL` | An encoder read fails | Sensor module | Any | A read succeeds |
| `TILT_ENCODER_FAIL` | As above (tilt encoder not read yet) | Sensor module | Any | A read succeeds |
| `HEALTH_MANAGER_STALL` | No health manager heartbeat for 100 ms | Control task | Armed, homing | Gimbal is `FREE` |
| `CONTROL_LOOP_STALL` | No control loop progress for 50 ms | Watchdog interrupt | Any | The loop resumes |
| `COMMS_LINK_LOST` | Host link down for 100 ms, including no host since boot | Link monitor | Any | The link is up |

| `WarningBit` | Raised when | Raised by | Clears when |
|---|---|---|---|
| `WATCHDOG_REBOOT` | The chip was reset by the hardware watchdog | Startup | Next boot that is not a watchdog reset |
| `COMMS_LINK_DOWN` | Host link down for 50 ms | Link monitor | The link is up |

The other `WarningBit` values (magnet strength, encoder read retry) are defined
but **nothing raises them yet**.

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

Limit faults clear once disarmed, so arming while still on a switch succeeds
and then faults and disarms again. An encoder fault blocks arming for as long
as the encoder keeps failing.

> **Current limitation:** nothing in the firmware sets the soft limits yet
> (homing is not implemented), so `GIMBAL_ARM` returns `UNSET_LIMITS` on real
> hardware.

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
| `test_limit_module` | When limit faults are raised, latched, cleared and resent |
| `test_sensor_module` | Encoder faults and faults that clear before being sent |
| `test_stall_detection` | Both stall detectors and the missed stall rule |
| `test_health_monitor` | Disarm decision, raised/active masks, repeat rate |
| `test_link_monitor` | Link warning and fault timing, clearing, and losses that end before being sent |
| `test_command` | Arming rejected with faults active, health read |
| `test_proto_codec` | `FaultReport` encoding |

Not covered by host tests: the health manager task's disarm action, the control
task, the timer interrupt and the hardware watchdog.

### Bench checks

Do these with the motor unloaded. Until soft limits can be set, the checks that
need the gimbal armed also need a temporary change that sets them.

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

## Adding a warning or fault

1. Add the value to `WarningBit` or `FaultBit` in `intcomm.proto`, numbered
   next in sequence (0-31), and regenerate both sides of the project.
2. Raise it from a module that follows the pattern in `sensor_module.c`: track
   what has been sent and what is unsent, and mark it sent only after the queue
   accepts it.
3. Give each independent reporter its own `fault_source_e` value or axis, or
   one will overwrite the other in the health monitor.
4. Add a host test.
