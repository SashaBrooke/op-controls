# Test Plan: `feat/protobuf-commands`

Checks that everything this branch adds works on hardware: the FreeRTOS port,
protobuf comms, fault handling and watchdogs, homing, motion planning and
tracking, tuning, streaming and the tilt guard.

Each test says whether host unit tests already cover it:

- **[U] only**: the unit tests fully cover the logic. No bench test needed
  beyond the gate in section 1.
- **[U] + [M]**: the logic is unit tested, but the hardware path (pins, timing,
  tasks, USB, flash) is not. Do the manual test.
- **[M]**: no unit test. The manual test is the only check.

Background for expected results: [safety.md](safety.md).

---

## 0. Before you start

**Equipment**

- Board with pan motor, AS5600 encoder and both limit switches (lower on
  GPIO 15, upper on GPIO 14).
- A way to cut motor power at once (switch on the driver supply). Keep a hand
  on it for every test that drives the motor.
- Host running `tools/comms_tui.py`.
- Optional: oscilloscope or logic analyser (section 3).

**TUI keys**

| Key | Action | Key | Action |
|---|---|---|---|
| `1` | Arm | `7` | Stream settings (`on 50 pan_pid=on status=off`) |
| `2` | Free | `8` | Set PID (`[pan\|tilt] kp=… ki=… kd=… tau=… kv=… int_min=… int_max=…`; only those given change) |
| `3` | Read state (`GIMBAL_READ`) | `9` | Revert PID |
| `4` | Read saved config | `0` | Read health |
| `A` | Read active config | `H` | Home |
| `5` | Save config | `M` | Set motion (`max_vel=90 homing_vel=30`) |
| `6` | Setpoint (`[pan\|tilt] deg [deg/s]`) | `R` | Revert motion |

**Record for each test**: pass or fail, the firmware commit, and anything odd
in the TUI log.

Start the TUI with `uv run comms_tui.py` (no port needed: it finds the board).

---

## 1. Automated gate [U]

Run before every bench session, on the commit being flashed:

```bash
./autobuild.sh --test
```

**Pass:** `100% tests passed, 0 tests failed out of 21`.

| Suite | Proves (no bench test needed for this logic) |
|---|---|
| `test_packet`, `test_proto_codec`, `test_comms_wire` | COBS framing with embedded zeros, CRC rejection, oversized and truncated frames, command decode, non-command packets rejected, command to ack round trip |
| `test_stream`, `test_fault_report` | Every outgoing stream message: degrees conversion, unset markers passed through, PID output before and after feedforward, every axis's homing phase, fault masks |
| `test_command`, `test_command_dual` | Every command's validation and ack code: arm, free, home, setpoint (range, wrap at 360, limits, velocity), PID and Kv, motion params, save, revert, config read (saved and active), gimbal read (limits in degrees, continuous, stream flags), stream settings, tilt rejected when absent and accepted when present |
| `test_gimbal_state` | Boot defaults: FREE, limits unset, pan present, tilt absent |
| `test_gimbal_homing`, `test_gimbal_homing_dual` | Homing start rules, limits applied only when every axis is done and all together, any failure sets no limits, stale run events ignored, continuous result |
| `test_homing_module` | Phase order, switch trip stops at once and holds, limits across encoder zero, accel-limited seek, lead clamp, continuous detection, timeout, stuck switch, switches too close, missing upper switch, all axes settled together before DONE, hold after DONE, abort, faults, restarts, tuned speeds |
| `test_limit_module` | Every limit-fault rule: armed, each homing phase, both switches at once, FREE clears the latch, events resent until queued |
| `test_motion_profile`, `test_motion_module` | No overshoot, accel and speed limits, tracking a moving target, stale target hold after 250 ms, stopping at soft limits, limits across encoder zero, continuous shortest path, invalid params never drive |
| `test_pid`, `test_rotary_utils` | PID terms and clamping, no derivative kick after reset or across zero, feedforward, shortest-path and wrap-around limit maths |
| `test_sensor_module` | Encoder fault raise and clear, last good angle held, faults that clear before queueing still reported |
| `test_health_monitor` | Disarm decision, per-source and per-axis masks, raised/active semantics, 1 s repeat |
| `test_link_monitor` | Link warning at 50 ms, fault at 100 ms, no host from boot, short dropouts ignored, clearing |
| `test_stall_detection` | Control-loop and health-manager stall rules, missed stalls reported as raised |

**Not unit tested** (the reason for the manual sections): the FreeRTOS tasks
and how they talk to each other, `control_task.c` as a whole,
`controller_module.c` (PWM and direction pins), GPIO and I2C, the USB
transport, the motor watchdog interrupt and hardware watchdog, flash
save and load, and real timing.

### 1.1 Build checks [M]

| # | Step | Expected |
|---|---|---|
| 1.1.1 | `./autobuild.sh --firmware` | Builds with no warnings from `src/`. Produces `build/ohpossum-controls.uf2` |
| 1.1.2 | Add `#define TILT_AXIS_PRESENT 1` at the top of `hardware_configuration.h` and build firmware. Revert afterwards | Fails with `Tilt pins are not assigned` |

---

## Bring-up order

The sections below are grouped by feature. On new hardware, add one piece at a
time and run only the sections that piece makes possible. Don't move on until
a stage passes.

The order matters:

- **Encoder before switches:** homing and arming are refused while
  `PAN_ENCODER_FAIL` is active.
- **Switches before motor power:** turning the axis by hand (5.1) proves the
  switches and the encoder direction, and sets the limits, so arming can be
  tested with no motor. If the motor or encoder direction is then wrong at
  stage 5, the axis runs into the opposite switch, which faults and stops it.
  That only works if the switches are already proven.

| Stage | Hardware connected | Run | Expect / notes |
|---|---|---|---|
| **0** | Nothing (PC only) | 1, 1.1, and `uv run pytest` in `tools/` | All passing. Flash the current firmware |
| **1** | Board on USB only | 2, 2A, 3, 8 (save, revert, persistence), 9, 10, 4.3 | `PAN_ENCODER_FAIL` is active throughout (no encoder): this is correct, and `1` and `H` answer `FAULTS_ACTIVE` (4.1.1) |
| **2** | + Encoder (magnet on the shaft, or a loose magnet) | 4.1.1, 4.1.2. Turn the magnet by hand and watch the axis stream angle | Fault clears. Angle follows the magnet smoothly across 0/360. Note which way of turning increases the angle |
| **3** | + Both limit switches. Motor driver not connected | Press each switch in FREE (fault while pressed, clears on release), 5.1 (homing by hand), 5.3.1, 5.3.2, 5.6. After a hand homing run: 6.1 to 6.6, 4.1.3, 4.2 (scope GPIO 6) | Switches recognised in the right phases, angle decreases towards the lower switch. Arming works with no motor. Watchdog tests show PWM forced to 0 on GPIO 6 |
| **4** | + Motor driver logic (PWM GPIO 6, DIR GPIO 8). **Motor supply off** | Hand-home (5.1), arm, set PID gains (`8`), send setpoints above and below the current angle (`6`). Scope GPIO 6 and 8 | Target above the angle: positive output, DIR low (CW). Below: DIR high. PWM grows with the error and never exceeds the output limit. FREE: PWM 0 |
| **5** | + Motor supply, motor **unloaded** (decoupled from the mechanism if possible) | Set modest gains first, and slow homing (`M homing_vel=15`). Then 5.2 (5.2.1 is the direction check), 5.3 to 5.5, 6, 7.1, 3.2 | Hand on the motor power switch. 5.2.1: moves towards the lower switch. If it moves the other way it faults at the upper switch: cut power, then swap the motor leads (or flip the encoder direction) and repeat stage 5 |
| **6** | Full mechanism and load | 5.2 again, 7 (including the tracking script), 7.3 (Kv), 9.5, 4.2.4. Re-tune gains and motion limits for the load | Homing finishes inside 30 s. Settle within 3.5 deg for 500 ms (loosen tuning if it can't settle). Save the final gains (`5`) |

Re-run stage 1 (2, 2A) after any reflash: it only takes a few minutes and
catches comms problems before anything moves.

## 2. Boot, USB link and acks

| # | Step | Expected | Cover |
|---|---|---|---|
| 2.1 | Flash. Power up with the TUI **closed**. Watch the motor for 10 s | No motion. Motor shaft turns freely by hand (drive off) | [M] |
| 2.2 | Open the TUI. Press `0`, then `3` | Health: `COMMS_LINK_LOST` and `COMMS_LINK_DOWN` **raised** in the first fault report, **active** = none now. State: `Mode=FREE`, pan `IDLE`, `limits=unset`, setpoint `-1` | [U] link rules + [M] |
| 2.3 | Watch the fault report line for 5 s | Repeats about once a second. The log only shows changes | [U] + [M] |
| 2.4 | Press `1` (arm) | `UNSET_LIMITS` | [U] + [M] |
| 2.5 | Close the TUI for 2 s, reopen | Report shows `COMMS_LINK_DOWN` and `COMMS_LINK_LOST` raised, active none | [U] + [M] |
| 2.6 | Unplug USB for a few seconds, plug it back in | The TUI reconnects by itself (section 2A). Both link bits raised, nothing else. Still FREE. (Dropouts shorter than 50 ms raise nothing; unit tested only, since a host re-enumerates on any real unplug) | [U] + [M] |
| 2.7 | If the board is a first flash of this layout: `4` | Saved config shows the defaults: gains 0, Kv 0, `max_vel=350`, `max_accel=1050`, `homing vel=45 acc=90` | [M] |
| 2.8 | Send any command | Every command gets exactly one ack, with the same packet id | [U] + [M] |

### 2A. Discovery and reconnection

Unit tests, from `tools/`: `uv run pytest` (Windows, Linux or the devcontainer).

- `test_discovery.py`: which boards match, and when to connect, pick or wait.
- `test_link.py`: connection handling against fake boards in memory. Covers
  every [U] step below, apart from real USB timing and OS port naming.

The manual steps confirm it with real USB, port names and drivers.

| # | Step | Expected | Cover |
|---|---|---|---|
| 2A.1 | `uv run comms_tui.py --list` with one board | One line: its port and a 16-character serial (not `000001`) | [M] |
| 2A.2 | Start the TUI with no board plugged in | Connection view: `No gimbals found`. No log lines | [U] + [M] |
| 2A.3 | Plug the board in | It appears in the list within about a second. It does **not** connect on its own | [U] + [M] |
| 2A.4 | Press its number | Connects. One `Connected:` line. State and health read straight away | [U] + [M] |
| 2A.5 | Unplug for 5 s | One `Disconnected` line, then silence. Status line `SEARCHING for board … N s`. Telemetry marked stale | [U] + [M] |
| 2A.6 | While unplugged, press `1` | `Not connected: ... not sent`. No crash | [U] + [M] |
| 2A.7 | Plug back in, into a different USB socket | Reconnects by itself (possibly on a different port name). Shows FREE, link bits raised. The `1` from 2A.6 is not sent | [U] + [M] |
| 2A.8 | Press the board's reset (or reflash it) while connected | Disconnects once, keeps searching through the reflash, reconnects when the firmware runs | [M] |
| 2A.9 | While connected, plug in a second Pico (any Pico SDK USB serial) | Ignored: still connected to the first | [U] + [M] |
| 2A.10 | Unplug the first board | Searches for that board only. Does **not** connect to the second | [U] + [M] |
| 2A.11 | While it's searching (2A.10), press `D` | `Stopped reconnecting` line. Connection view lists the boards present. Plugging the first board back in only adds it to the list | [U] + [M] |
| 2A.12 | While connected, press `D` | Connection view lists every board, including this one. Press a number: connects to that one | [U] + [M] |
| 2A.13 | `uv run comms_tui.py --serial <first few characters>` | Connects to that board straight away, without the connection view | [U] + [M] |
| 2A.14 | Open another program on the board's port, then choose the board in the TUI | One `Can't open` line, with a count that goes up; no flood. Connects once the other program closes the port | [U] + [M] |
| 2A.15 | First flash of this firmware on Windows | The board may get a new COM number once (new serial). It still appears in the connection view | [M] |

---

## 3. Control loop timing [M] (optional, needs a scope)

GPIO 18 is high while the control loop body runs. The sync task also pulses
it briefly every 1 ms, so expect both. The other debug outputs: GPIO 16 error
(stack overflow), 17 any fault active, 19 USB mounted, 20 host link (DTR),
21 sending to the host (see `hardware_configuration.h`).

| # | Step | Expected |
|---|---|---|
| 3.1 | Scope GPIO 18 in FREE | Loop starts every 1.000 ms (1 kHz), no gaps |
| 3.2 | Arm (after homing, section 5) and move with streams at 200 Hz and all flags on | Still 1 kHz with no gaps. Loop body well under 1 ms |
| 3.3 | GPIO 16 (error) | Low at all times |
| 3.4 | GPIO 19 (mounted) and 20 (link) with the TUI closed, then connected, then closed again | 19 high whenever plugged in. 20 high only while the TUI has the port open, low within moments of closing it |
| 3.5 | GPIO 17 (fault) with the TUI closed | Goes high about 100 ms after the TUI closes (`COMMS_LINK_LOST`), even though no report can be sent. Also high while a limit switch is pressed or the encoder is unplugged |

---

## 4. Faults and watchdogs

### 4.1 Encoder

| # | Step | Expected | Cover |
|---|---|---|---|
| 4.1.1 | In FREE, unplug the encoder I2C lead | `PAN_ENCODER_FAIL` active. `1` gives `FAULTS_ACTIVE`, `H` gives `FAULTS_ACTIVE` | [U] + [M] |
| 4.1.2 | Plug it back in | Fault clears. Angle reads correctly again | [U] + [M] |
| 4.1.3 | While armed (after section 5), unplug the encoder | Motor stops at once, gimbal goes FREE, fault reported. Arming refused until it reads again | [U] + [M] |

### 4.2 Control loop stall and watchdogs [M]

These need a **temporary** code change. Build it, test, then revert it.

| # | Change | Expected |
|---|---|---|
| 4.2.1 | `busy_wait_ms(70);` once in the control loop (for example after 10 s, from a counter) | `CONTROL_LOOP_STALL` raised and reported, PWM goes to zero, no reboot. Clears once the loop resumes; gimbal FREE |
| 4.2.2 | Same with 300 ms | Board reboots (USB drops and re-enumerates). After reconnecting: `WATCHDOG_REBOOT` warning active, gimbal FREE, limits unset |
| 4.2.3 | Power-cycle normally after 4.2.2 | `WATCHDOG_REBOOT` gone |
| 4.2.4 | While armed and holding, stall the health manager task (`busy_wait_ms(500)` in its loop, once) | PWM drops to zero. `HEALTH_MANAGER_STALL` reported once the health manager runs again, then the gimbal goes FREE |

Unit tests cover the stall decision rules (`test_stall_detection`). The
interrupt, the hardware watchdog and the PWM cut only exist on hardware.

### 4.3 Flash save under load [M]

| # | Step | Expected |
|---|---|---|
| 4.3.1 | In FREE, with streams on, press `5` ten times in a row | Every save acks `OK`. No `CONTROL_LOOP_STALL`, no reboot, no CRC errors in the TUI |
| 4.3.2 | Power-cycle. `4` | Saved values survive the reboot |

---

## 5. Homing

**Before homing**: set PID gains that hold position (`8`) and save them (`5`).
Start every run with the axis off both switches: a pressed switch is a fault
in every mode, so `H` is refused on a switch. The one exception is the switch a
run is seeking or clearing (rules: [safety.md, Limit switches](safety.md#limit-switches)).
Gains of 0 mean the motor never moves, and homing times out.

### 5.1 Switch wiring and encoder direction, motor power OFF [M]

Checks the pin mapping and encoder direction without the motor moving. With
the driver supply off, you turn the axis by hand and homing follows it. Each
run must finish within the 30 s timeout.

| # | Step | Expected |
|---|---|---|
| 5.1.1 | Motor power off, axis in the middle of its travel. `H` | `HOMING`, phase `SEEK_LOWER` |
| 5.1.2 | Turn the axis by hand towards the lower switch, watching the angle (`3`, or the axis stream) | The angle **decreases** towards the lower switch. When the switch trips: phase `CLEAR_LOWER`, no fault |
| 5.1.3 | Turn it back off the lower switch | Phase `SEEK_UPPER` about 20 ms after the switch releases |
| 5.1.4 | Turn it all the way to the upper switch | Phase `CLEAR_UPPER`, no fault |
| 5.1.5 | Turn it off the upper switch, to roughly the middle, and hold it still for a second | `SEEK_MIDDLE`, then `DONE` once within 3.5 deg of the middle for 500 ms, then FREE. `3` shows the limits set |
| 5.1.6 | `H`, then while in `SEEK_LOWER` turn the axis onto the **upper** switch | `PAN_UPPER_LIMIT` fault, gimbal FREE, phase `IDLE` |
| 5.1.7 | `H`, then press **both** switch levers by hand | Both limit faults, gimbal FREE |
| 5.1.8 | `H` and leave it for 30 s | Phase `FAILED`, `PAN_HOMING_FAILED` warning, gimbal FREE, limits unset |
| 5.1.9 | `H` again | The warning clears as the new run starts |

What failures mean:
- A fault at 5.1.2: the switches are swapped, or on the wrong pins.
- The angle increases towards the lower switch: the encoder direction is
  reversed relative to the switches. Homing would fail ("switches too close"
  at the upper switch).
- No phase change when a switch trips: that switch isn't being read (pin or
  wiring).

### 5.2 Full run, motor power ON [U] + [M]

Start with the axis somewhere in the middle of its travel, off both switches.

| # | Step | Expected |
|---|---|---|
| 5.2.1 | `H` | The axis moves towards the **lower** switch (angle decreasing), with a smooth start, not a jump. If it moves the other way, cut the power: it will fault at the upper switch, which is safe, but motor or encoder direction is wrong |
| 5.2.2 | Watch the lower switch | Motor stops the moment it trips and is held at that angle (pulled back if it coasted past) for about 200 ms, then backs off |
| 5.2.3 | Watch it go to the upper switch | Same behaviour at the upper switch |
| 5.2.4 | Watch it move to the middle | Smooth trapezoidal move. It holds there (drive on) for at least 500 ms, then the gimbal goes FREE and the axis stays put |
| 5.2.5 | Check the status log | Phases in order: `SEEK_LOWER`, `CLEAR_LOWER`, `SEEK_UPPER`, `CLEAR_UPPER`, `SEEK_MIDDLE`, `DONE`, then mode FREE |
| 5.2.6 | `3` | `limits` = soft limits 5 deg inside the switch angles. Switch angles look right against the angle you see when the axis is on each switch. Setpoint = the middle. Pan phase `DONE` |
| 5.2.7 | Time the whole run | Well under 30 s |
| 5.2.8 | Press `3` partway through a second run | Limits read `unset` until the run finishes |

### 5.3 Start conditions and command rules [U] + [M]

| # | Step | Expected |
|---|---|---|
| 5.3.1 | Rest the axis on the **lower** switch, `H` | `FAULTS_ACTIVE` (the switch is a fault while FREE). No motion. Move it off by hand: the fault clears, and `H` is accepted |
| 5.3.2 | Rest the axis on the **upper** switch, `H` | `FAULTS_ACTIVE` (`PAN_UPPER_LIMIT` already active while FREE). No motion |
| 5.3.3 | `H`, then `H` again mid-run | Second one: `HOMING_ACTIVE`. Run carries on |
| 5.3.4 | `H`, then `1` mid-run | `HOMING_ACTIVE`. Run carries on |
| 5.3.5 | `H`, then `2` mid-run | Motor stops, mode FREE, phase `IDLE`. No warning |
| 5.3.6 | Arm (after a good run), then `H` | `OPERATION_FAILED`, still armed |
| 5.3.7 | With an encoder fault active (4.1.1), `H` | `FAULTS_ACTIVE` |
| 5.3.8 | Mid-run, close the TUI | Motor stops within about 100 ms. On reopening: link bits raised, mode FREE, phase `IDLE`, limits unset |

### 5.4 Faults during a run [U] + [M]

| # | Step | Expected |
|---|---|---|
| 5.4.1 | During `SEEK_MIDDLE`, press either switch by hand | That limit fault, motor stops, gimbal FREE, no limits set |
| 5.4.2 | With the pan PID stream on, hold the axis during `SEEK_LOWER` | `Setpt` stays within 10 deg of `Meas` (the lead limit) however long you hold it. When released it carries on smoothly, without a jump |
| 5.4.3 | Push the axis off the middle by hand during the 500 ms settle | It returns. It only finishes once it has been still for a full 500 ms |

Unit tests only (no bench test): stuck switch (never releases), switches less
than 20 deg apart, a full turn up without an upper switch, limits across the
encoder zero, continuous axes (full turn with no switches). Test continuous
on hardware only if you have a slip-ring build.

### 5.5 Tuned homing speed [U] + [M]

| # | Step | Expected |
|---|---|---|
| 5.5.1 | `M` `homing_vel=20`, then `H` | Visibly slower seek than the default 45 deg/s |
| 5.5.2 | `M` `homing_vel=60` partway through a run | No change until the next run |
| 5.5.3 | `R` | Back to the saved value |

### 5.6 After reboot [M]

| # | Step | Expected |
|---|---|---|
| 5.6.1 | Home, then power-cycle | Boots FREE, limits unset. Arming refused until homed again |

---

## 6. Arming and limits

Home first (5.2).

| # | Step | Expected | Cover |
|---|---|---|---|
| 6.1 | Push the axis by hand outside a soft limit (between soft limit and switch), `1` | `OUT_OF_LIMITS` | [U] + [M] |
| 6.2 | Move it back inside, `1` | `OK`. Holds its current position with no jump | [U] + [M] |
| 6.3 | `6` with an angle outside the soft limits | `OUT_OF_LIMITS`, no motion | [U] |
| 6.4 | `6` with `361` or `-1` | `INVALID_DATA` | [U] |
| 6.5 | While armed, press a limit switch by hand and hold it | Motor stops at once, gimbal FREE, limit fault reported. Stays active while held; `1` gives `FAULTS_ACTIVE`. Release: clears after about 20 ms, and re-arming works | [U] + [M] |
| 6.6 | While armed, close the TUI | Within about 100 ms the gimbal goes FREE. On reopening, both link bits raised | [U] + [M] |
| 6.7 | While armed, `5` | `OPERATION_FAILED` (save only in FREE) | [U] |

---

## 7. Motion and tracking

Home and arm first. Turn on the pan PID stream: `7` then `on 50 pan_pid=on`.

### 7.1 Still setpoints [U] + [M]

| # | Step | Expected |
|---|---|---|
| 7.1.1 | `6` with a large move (for example 90 deg away) | Smooth accelerate, cruise, decelerate. PID stream `Setpt` ramps rather than jumping, and doesn't overshoot the target |
| 7.1.2 | `M` `max_vel=30`, repeat | Noticeably slower. `Setpt` moves at no more than 30 deg/s |
| 7.1.3 | `M` `max_accel=60`, repeat | Gentler start and stop |
| 7.1.4 | `R` | Back to saved limits |
| 7.1.5 | `6` with the soft limit itself | Stops on the soft limit, no limit-switch fault |

### 7.2 Moving targets [U] + [M]

| # | Step | Expected |
|---|---|---|
| 7.2.1 | `6` `pan <angle> 20` (20 deg/s), sent once | Moves at about 20 deg/s for 250 ms (about 5 deg past the angle), then stops. `Setpt` velocity in the stream returns to 0 |
| 7.2.2 | Run the tracking script below at 30 Hz | Smooth, continuous motion with no stop-start at each update. Stream velocity close to the commanded one |
| 7.2.3 | Same script, aimed out past a soft limit | Slows and stops on the soft limit. No limit-switch fault |
| 7.2.4 | Stop the script while it's moving | Stops within about 250 ms, then (port closed) goes FREE within about 100 ms |

Tracking script. Close the TUI first: only one program can hold the port.
The gimbal must be homed; closing the TUI leaves it FREE with limits still set.

```python
# Run from tools/:  uv run python track.py <PORT>   (find the port with: uv run comms_tui.py --list)
import sys, time, threading, serial
import intcomm_pb2 as pb
from comms_tui import frame_packet

ser = serial.Serial(sys.argv[1], 115200, timeout=0.05)
ser.dtr = True
threading.Thread(target=lambda: [ser.read(256) for _ in iter(int, 1)], daemon=True).start()

def send(cmd, pid=[1]):
    cmd.packet_id = pid[0]; pid[0] += 1
    ser.write(frame_packet(pb.IntcommPacket(command=cmd)))

time.sleep(0.5)                                  # Link up, faults clear
send(pb.Command(system_action=pb.GIMBAL_ARM))
time.sleep(0.5)

start, vel = 150.0, 15.0                         # deg, deg/s: pick to suit your limits
t0 = time.time()
while time.time() - t0 < 6:                      # 30 Hz for 6 s
    angle = start + vel * (time.time() - t0)
    send(pb.Command(setpoint_command=pb.SetpointCommand(axis=pb.PAN, setpoint=angle, velocity=vel)))
    time.sleep(1 / 30)
ser.close()
```

### 7.3 Feedforward [U] + [M]

| # | Step | Expected |
|---|---|---|
| 7.3.1 | During 7.2.2, read the PID stream | `FF=0.00` with Kv 0. `Total` = `PID` |
| 7.3.2 | `8` `kv=0.01`, rerun 7.2.2 | `FF` is about 0.01 x velocity in counts/s. `Total` = `PID` + `FF` (clamped to the output limits). Tracking lag smaller |
| 7.3.3 | Set Kv back to 0 | Behaviour as in 7.3.1 |

---

## 8. Tuning and config

| # | Step | Expected | Cover |
|---|---|---|---|
| 8.1 | `8` new gains, then `A` and `4` | Active shows the new gains, saved shows the old ones | [U] |
| 8.2 | `9` | Active back to saved | [U] |
| 8.3 | `8` with a negative gain or Kv | `INVALID_DATA`, nothing changes | [U] |
| 8.4 | `M` with `max_vel=0` | `INVALID_DATA` | [U] |
| 8.5 | Set gains and motion params, `5`, power-cycle, `4` and `A` | Both show the saved values after reboot | [U] + [M] |
| 8.6 | `3` after an unsaved change | `saved_configuration` false. True after `5` | [U] |
| 8.7 | Change gains **while armed and holding** | Takes effect at once, without a jump in the motor output | [M] |

---

## 9. Streaming

| # | Step | Expected | Cover |
|---|---|---|---|
| 9.1 | `7` `on 1`, `on 200`, then `0` and `201` | 1 and 200 accepted (watch packet counts), 0 and 201 give `INVALID_DATA` | [U] + [M] |
| 9.2 | `7` `pan_pid=on status=off`, then `3` | Only the named flags change. The state line lists the flags that are on | [U] + [M] |
| 9.3 | `7` `off` | Axis and PID streams stop. Status still arrives on mode or phase changes (try `H` then `2`) | [M] |
| 9.4 | `7` `status=off`, then `H` | No status messages at all | [M] |
| 9.5 | `on 200` with every flag on, for 60 s, armed and moving | No CRC errors in the TUI. Commands still ack. Control loop timing unaffected (3.2) | [M] |
| 9.6 | Power-cycle, `3` | Flags back to defaults: axis on, PID off, status on, 1 Hz | [M] |
| 9.7 | PID stream fields with a still target | `Setpt` = target, velocity 0, `PID`/`FF`/`Total` consistent | [U] + [M] |

---

## 10. Tilt guard (tilt not fitted)

| # | Step | Expected | Cover |
|---|---|---|---|
| 10.1 | `6` `tilt 90`, `8` `tilt kp=1`, `9` `tilt`, `M` `tilt max_vel=90` | All `INVALID_DATA` | [U] |
| 10.2 | `3` | No tilt limits or tilt angles reported | [U] + [M] |
| 10.3 | `0` over a minute | No `TILT_ENCODER_FAIL` ever | [M] |
| 10.4 | Full homing run (5.2) | Pan only. Completes without waiting for tilt | [U] + [M] |

Dual-axis behaviour (both axes homed together, limits set together, one
failing frees both) is unit tested by `test_gimbal_homing_dual` and
`test_command_dual`. It needs bench testing once tilt hardware exists.

---

## 11. Behaviour carried over from `main`

Quick checks that the port kept the original behaviour. Most are covered
above. The rest are listed here so nothing is missed.

| # | Original behaviour | Check |
|---|---|---|
| 11.1 | Positive PID output drives CW (direction pin low) | 5.2.1 (moves towards lower when seeking lower) |
| 11.2 | PWM range 0 to 100 | Axis stream `PWM` never above 100 |
| 11.3 | FREE resets the PID and zeroes the motor | 2.1, 5.3.5 |
| 11.4 | Arming holds the current position | 6.2 |
| 11.5 | Setpoints must be inside the soft limits | 6.3 |
| 11.6 | PID revert and config save | 8.2, 8.5 |
| 11.7 | Homing: lower first, 5 deg soft-limit offset, ends FREE at the middle | 5.2 |
| 11.8 | Outside the soft limits while armed, the PID drives back to the nearest limit | [U] `test_pid_out_of_limits_recovery_drives_to_nearest_limit` |

---

## 12. Sign-off

| Section | Result | Commit | Notes |
|---|---|---|---|
| 1 Automated gate | | | |
| 2 Boot and link | | | |
| 2A Discovery and reconnection | | | |
| 3 Timing | | | |
| 4 Faults and watchdogs | | | |
| 5 Homing | | | |
| 6 Arming and limits | | | |
| 7 Motion and tracking | | | |
| 8 Tuning and config | | | |
| 9 Streaming | | | |
| 10 Tilt guard | | | |
| 11 Carried over | | | |
