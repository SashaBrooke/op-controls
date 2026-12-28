#!/usr/bin/env python3
import curses
import struct
import sys
import threading
import time
from collections import deque

import argparse
import os

import serial
from serial.tools import list_ports

import intcomm_pb2 as pb
from discovery import CONNECT, PICK, Board, Target, decide, matching_boards
from prompts import (parse_axis_only, parse_motion_params, parse_pid_params,
                     parse_setpoint, parse_stream_command)

# --- COBS & CRC-16 Framing ---

def crc16_ccitt(data: bytes, init: int = 0x0000) -> int:
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx = 0
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)

def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    idx = 0
    while idx < len(data):
        code = data[idx]
        if code == 0 or idx + code > len(data) + 1:
            raise ValueError("Invalid COBS frame")
        idx += 1
        for _ in range(1, code):
            out.append(data[idx])
            idx += 1
        if code < 0xFF and idx < len(data):
            out.append(0)
    return bytes(out)

def frame_packet(pkt: pb.IntcommPacket) -> bytes:
    payload = pkt.SerializeToString()
    crc = crc16_ccitt(payload)
    raw = payload + struct.pack(">H", crc)
    return cobs_encode(raw) + b"\x00"

def unframe_packet(frame: bytes) -> pb.IntcommPacket:
    raw = cobs_decode(frame)
    if len(raw) < 3:
        raise ValueError("Frame too short")
    payload, rx_crc = raw[:-2], struct.unpack(">H", raw[-2:])[0]
    calc_crc = crc16_ccitt(payload)
    if rx_crc != calc_crc:
        raise ValueError(f"CRC mismatch: rx=0x{rx_crc:04X} calc=0x{calc_crc:04X}")
    pkt = pb.IntcommPacket()
    pkt.ParseFromString(payload)
    return pkt

def limits_text(lim) -> str:
    if lim.continuous:
        return "limits=continuous"
    if lim.is_set:
        return (f"limits={lim.lower_limit:.1f}..{lim.upper_limit:.1f} "
                f"(switches {lim.hw_lower_limit:.1f}..{lim.hw_upper_limit:.1f})")
    return "limits=unset"

def pid_text(p) -> str:
    return (f"Kp={p.kp:.3f} Ki={p.ki:.3f} Kd={p.kd:.4f} tau={p.tau:.3f} Kv={p.kv:.4f} "
            f"out={p.out_lim_min:.0f}..{p.out_lim_max:.0f} int={p.int_lim_min:.1f}..{p.int_lim_max:.1f}")


def motion_text(m) -> str:
    return (f"vel={m.max_vel:.1f} acc={m.max_accel:.1f} "
            f"homing vel={m.homing_vel:.1f} acc={m.homing_accel:.1f}")

def pid_command(text: str) -> pb.Command:
    axis, params = parse_pid_params(text)
    return pb.Command(pid_set_command=pb.PidSetCommand(axis=axis, params=params))


def motion_command(text: str) -> pb.Command:
    axis, params = parse_motion_params(text)
    return pb.Command(motion_set_command=pb.MotionSetCommand(axis=axis, params=params))


def bit_names(enum, mask: int) -> str:
    names = [name for name, bit in enum.items() if mask >> bit & 1]
    return ",".join(names) or "none"

# --- TUI Application ---

SEARCHING = "SEARCHING"
PICKING = "PICKING"
CONNECTED = "CONNECTED"

SEARCH_PERIOD_S = 0.5
OPEN_ERROR_GRACE_S = 5.0  # A port that won't open for this long is reported (Windows can take a few seconds after a replug)
STOP_TIMEOUT_S = 2.0      # Quit waits this long for the port to close
WRITE_TIMEOUT_S = 0.5     # A send that can't finish in this time counts as a lost link
NEW_PORT_SETTLE_S = 1.0   # A port that has just appeared is left alone this long before opening
SLOW_CALL_S = 1.0         # An OS call taking longer than this is shown on the status line


def describe_open_error(e: Exception) -> str:
    """pyserial's open errors, in a few words."""
    text = str(e)
    # Checked first: Windows also wraps this one in PermissionError(13)
    if "not functioning" in text or "FileNotFoundError" in text or "No such file" in text:
        return "not ready"
    if ("PermissionError(13" in text or "Access is denied" in text
            or "Permission denied" in text or getattr(e, "errno", None) == 13):
        return "access denied (is another program using it?)"
    if "busy" in text.lower() or getattr(e, "errno", None) == 16:
        return "busy (is another program using it?)"
    return text if len(text) <= 80 else text[:77] + "..."


class CommsTUI:
    """
    Starts in the connection view, listing every gimbal found (one or many):
    nothing connects until you choose. After that the session is locked to
    that board: if the link drops, it reconnects to that board only, under
    whatever port name it comes back on. [D], while connected or reconnecting,
    drops it and goes back to the connection view.

    A board given on the command line (--serial, --port) is already a choice,
    so it connects without the connection view.
    """

    def __init__(self, baud: int = 115200, target: Target = None):
        self.baud = baud
        self.target = target or Target()  # Locked to one board once chosen
        chosen = bool(self.target.serial or self.target.port)
        self.state = SEARCHING if chosen else PICKING
        self.ser = None
        self.board = None
        self.candidates = []               # Shown by the picker
        self.search_started = time.monotonic()
        self.open_failing_since = None     # Start of the current run of failed opens
        self.first_seen = {}               # When each listed port appeared
        self.busy = None                   # (what, since): an OS call the worker is inside
        self.link_lock = threading.Lock()  # Guards ser, state, board and pending_drop

        # Only the worker thread opens, reads and closes the port. Closing it
        # from another thread mid-read can hang on Windows, so the UI asks
        # (pending_drop) and wakes the worker instead
        self.worker = None
        self.wake = threading.Event()
        self.pending_drop = None

        # Bumped by every pick and every [D], so an open the OS only finishes
        # afterwards is recognised as stale and closed, not connected to
        self.session = 0

        self.running = True
        self.lock = threading.Lock()       # Guards the log and telemetry
        self.packet_id = 1

        self.logs = deque(maxlen=200)
        self.last_log = None
        self.last_log_count = 0
        self.stale = True
        self.latest_axis = "No AxisInfo stream received yet"
        self.latest_pid = "No PidInfo stream received yet"
        self.latest_health = "No FaultReport received yet"
        self.latest_status = "No GimbalStatus received yet"
        self.stream_counts = {"axis": 0, "pid": 0, "crc_err": 0}

    def log(self, msg: str):
        """Repeats of the same message become one line with a count, so nothing floods the log."""
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            if msg == self.last_log and self.logs:
                self.last_log_count += 1
                self.logs[-1] = f"[{ts}] {msg} (x{self.last_log_count})"
            else:
                self.last_log = msg
                self.last_log_count = 1
                self.logs.append(f"[{ts}] {msg}")

    # --- Connection ---

    def _connect(self, board: Board) -> bool:
        with self.link_lock:
            session = self.session
        ser = None
        try:
            # Configure, then open with DTR held low, then raise it. The firmware
            # counts the link as up only while DTR is set, and as soon as it is
            # it sends a fault report with what was raised while nobody was
            # connected (COMMS_LINK_LOST etc.), once. pyserial clears its receive
            # buffer inside open(), so with DTR already up that report would be
            # lost. Raising DTR after open() means it arrives once we're listening
            ser = serial.Serial()  # Not opened yet
            ser.port = board.port
            ser.baudrate = self.baud
            ser.timeout = 0.05
            ser.write_timeout = WRITE_TIMEOUT_S
            ser.dtr = False
            ser.rts = False
            self._os_call(f"opening {board.port}", ser.open)
            ser.rts = True
            ser.dtr = True
        except (serial.SerialException, OSError, ValueError) as e:
            # Opened but not configured: close it, or this program keeps the
            # port and every later attempt is refused
            if ser is not None:
                try:
                    ser.close()
                except (serial.SerialException, OSError):
                    pass
            self._open_failed(board, e)
            return False
        self.open_failing_since = None

        with self.link_lock:
            stale = self.session != session
            if not stale:
                self.ser = ser
        if stale:
            # [D] or another pick happened while the OS was opening it
            self._os_call(f"closing {board.port}", ser.close)
            self.log(f"{board.port} opened after you had moved on: closed it")
            return False

        with self.link_lock:
            self.board = board
            self.target = Target.for_board(board)  # Lock the session to this board
            self.state = CONNECTED
        with self.lock:
            self.stale = False
        self.log(f"Connected: {board.label()}")

        # Show the real state straight away (after a reconnect it will be FREE)
        self.send_command(pb.Command(system_action=pb.GIMBAL_READ))
        self.send_command(pb.Command(system_action=pb.HEALTH_READ))
        return True

    def _open_failed(self, board: Board, e: Exception):
        """
        Quiet at first: just after an unplug or replug, Windows can list a port
        that can't be opened yet. Reported only if it keeps failing (most likely
        another program has the port).
        """
        now = time.monotonic()
        if self.open_failing_since is None:
            self.open_failing_since = now
        if now - self.open_failing_since >= OPEN_ERROR_GRACE_S:
            self.log(f"Can't open {board.port}: {describe_open_error(e)}")  # Repeats collapse into a count

    def _drop(self, reason: str, next_state: str = SEARCHING, failed=None):
        """
        Close the port once, log once, and go back to looking. Safe to call twice.
        `failed` is the port a read or write failed on: ignored if that port is
        no longer the current one (already dropped, perhaps by [D]).
        """
        with self.link_lock:
            ser, board = self.ser, self.board
            if failed is not None and ser is not failed:
                return
            if ser is None and (next_state is None or self.state == next_state):
                return
            self.ser = None
            if next_state is not None:  # None: close only, the UI has already moved on
                self.state = next_state
                self.search_started = time.monotonic()
        if ser is not None:
            try:
                self._os_call(f"closing {board.port}", ser.close)  # So Linux reuses the same ttyACM name
            except (serial.SerialException, OSError):
                pass
            with self.lock:
                self.stale = True
            self.log(f"Disconnected from {board.port}: {reason}")

    def _request_drop(self, reason: str, next_state: str = SEARCHING, failed=None):
        """For other threads: the worker closes the port at its next step (within 50 ms)."""
        with self.link_lock:
            # [D] (close only: the view has already changed) wins over a plain disconnect
            if self.pending_drop is None or next_state is None:
                self.pending_drop = (reason, next_state, failed)
        self.wake.set()

    def start_worker(self):
        self.worker = threading.Thread(target=self.link_worker, daemon=True)
        self.worker.start()

    def stop(self, timeout: float = STOP_TIMEOUT_S) -> bool:
        """Stop the worker, which closes the port. False if it didn't finish in time."""
        self.running = False
        self.wake.set()
        if self.worker is not None:
            self.worker.join(timeout)
            return not self.worker.is_alive()
        self._drop("quit")
        return True

    def disconnect_and_pick(self):
        """
        [D], while connected or reconnecting: drop the board and go back to the
        connection view, which lists every gimbal found, this one included.
        """
        with self.link_lock:
            was_reconnecting = self.state == SEARCHING and self.ser is None
            given_up = self.target.describe()
            # The view changes now, even if the worker is stuck in an OS call;
            # it closes the port as soon as it's free
            self.target = Target()
            self.session += 1
            self.state = PICKING
            self.search_started = time.monotonic()
        self._request_drop("disconnected by user", next_state=None)
        if was_reconnecting:
            self.log(f"Stopped reconnecting to {given_up}")

    def pick(self, index: int):
        with self.link_lock:
            if self.state != PICKING or not 0 <= index < len(self.candidates):
                return
            board = self.candidates[index]
            self.target = Target.for_board(board)
            self.session += 1
            self.state = SEARCHING
            self.search_started = time.monotonic()
        self.wake.set()  # Connect now, not at the next search

    def _os_call(self, what: str, fn, *args, **kwargs):
        """
        Runs a call into the OS that can block (listing, opening, closing ports),
        noting what it is so the status line can show it if it takes a while.
        """
        started = time.monotonic()
        with self.link_lock:
            self.busy = (what, started)
        try:
            return fn(*args, **kwargs)
        finally:
            with self.link_lock:
                self.busy = None
            took = time.monotonic() - started
            if took >= 2 * SLOW_CALL_S:
                self.log(f"The OS took {took:.0f} s {what}")

    def stuck_on(self) -> str:
        """What the worker is waiting on, if it has been a while ('' if nothing)."""
        with self.link_lock:
            busy = self.busy
        if busy is None:
            return ""
        what, since = busy
        waited = time.monotonic() - since
        return f"{what} ({waited:.0f} s)" if waited >= SLOW_CALL_S else ""

    def _settled(self, boards):
        """Boards listed for at least NEW_PORT_SETTLE_S: just after a plug-in
        the OS may still be setting the port up, and opening it then can block."""
        now = time.monotonic()
        keys = {(b.port, b.serial) for b in boards}
        self.first_seen = {k: self.first_seen.get(k, now) for k in keys}
        return [b for b in boards if now - self.first_seen[(b.port, b.serial)] >= NEW_PORT_SETTLE_S]

    def _search(self):
        try:
            ports = self._os_call("listing ports", list_ports.comports)
        except OSError:
            return
        with self.link_lock:
            target = self.target
            state = self.state
        boards = matching_boards(ports, target)

        if state == PICKING:
            with self.link_lock:
                self.candidates = boards
            return

        action = decide(boards)
        if action != CONNECT:
            self.open_failing_since = None  # Not listed any more: start counting afresh
        if action == CONNECT:
            settled = self._settled(boards)
            if settled:
                self._connect(settled[0])  # Otherwise try at a later search
        elif action == PICK:
            with self.link_lock:
                self.candidates = boards
                self.state = PICKING
            self.log(f"{len(boards)} gimbals found: choose one")

    def link_worker(self):
        """Owns the connection: search, connect, read, and search again on any error."""
        buf = bytearray()
        while self.running:
            with self.link_lock:
                request, self.pending_drop = self.pending_drop, None
            if request is not None:
                self._drop(*request)

            with self.link_lock:
                ser = self.ser
            if ser is None:
                buf.clear()
                self._search()
                self.wake.wait(SEARCH_PERIOD_S)  # A request or a pick wakes it early
                self.wake.clear()
                continue

            try:
                chunk = ser.read(256)
            except (serial.SerialException, OSError, TypeError, AttributeError):
                self._drop("device removed or reset", failed=ser)
                continue

            for b in chunk:
                if b == 0x00:
                    if buf:
                        self._handle_frame(bytes(buf))
                    buf.clear()
                else:
                    buf.append(b)

        self._drop("quit")  # Closed here, on the thread that reads it

    def send_command(self, cmd: pb.Command):
        """Sent now or not at all: commands are never queued for after a reconnect."""
        kind = cmd.WhichOneof("cmd")
        with self.link_lock:
            ser = self.ser
        if ser is None:
            self.log(f"Not connected: {kind} not sent")
            return

        cmd.packet_id = self.packet_id
        self.packet_id += 1
        wire = frame_packet(pb.IntcommPacket(command=cmd))
        try:
            # Waits for the bytes to go, but never longer than WRITE_TIMEOUT_S, so a
            # stuck device can't freeze the UI. (No flush(): on Windows it loops
            # until the output drains, which a stuck device never does)
            ser.write(wire)
        except (serial.SerialException, OSError, TypeError, AttributeError):
            self._request_drop("device removed or reset", failed=ser)
            self.log(f"Not connected: {kind} not sent")
            return
        self.log(f"TX Command (id={cmd.packet_id}, type={kind})")

    def _handle_frame(self, frame: bytes):
        try:
            pkt = unframe_packet(frame)
        except Exception as e:
            with self.lock:
                self.stream_counts["crc_err"] += 1
            self.log(f"RX Drop: {e}")  # Repeats collapse into one line
            return

        which = pkt.WhichOneof("payload")
        if which == "ack":
            ack = pkt.ack
            code_name = pb.AckCode.Name(ack.code)
            resp_type = ack.WhichOneof("response_data")
            extra = ""
            if resp_type == "config_data":
                c = ack.config_data
                extra = (f" | Pan {pid_text(c.pan_pid)} {motion_text(c.pan_motion)}"
                         + (f" | Tilt {pid_text(c.tilt_pid)} {motion_text(c.tilt_motion)}"
                            if c.HasField("tilt_pid") else ""))
            elif resp_type == "state_data":
                s = ack.state_data
                mode_name = pb.GimbalMode.Name(s.mode)
                f = s.stream_flags
                flags = ",".join(name for name, on in (
                    ("pan_axis", f.pan_axis_stream), ("pan_pid", f.pan_pid_stream),
                    ("tilt_axis", f.tilt_axis_stream), ("tilt_pid", f.tilt_pid_stream),
                    ("status", f.status_stream)) if on) or "none"
                extra = (f" | Mode={mode_name} Angle={s.pan_current_angle:.1f} "
                         f"Setpt={s.pan_setpoint:.1f} Rate={s.stream_rate_hz}Hz "
                         f"Streaming={'on' if s.streaming_global else 'off'} ({flags})"
                         f" | Pan {pb.HomingPhase.Name(s.pan_homing_phase)} {limits_text(s.pan_limits)}"
                         + (f" | Tilt {pb.HomingPhase.Name(s.tilt_homing_phase)} "
                            f"Angle={s.tilt_current_angle:.1f} Setpt={s.tilt_setpoint:.1f} "
                            f"{limits_text(s.tilt_limits)}" if s.HasField("tilt_limits") else ""))
            elif resp_type == "health_data":
                d = ack.health_data
                extra = (f" | Faults={bit_names(pb.FaultBit, d.active_faults)} "
                         f"Warnings={bit_names(pb.WarningBit, d.active_warnings)}")
            self.log(f"RX ACK (id={ack.packet_id}): {code_name}{extra}")

        elif which == "stream":
            st = pkt.stream
            stype = st.WhichOneof("data")
            if stype == "fault_report":
                r = st.fault_report
                health = (
                    f"Faults={bit_names(pb.FaultBit, r.active_faults)} "
                    f"(raised {bit_names(pb.FaultBit, r.raised_faults)}) | "
                    f"Warnings={bit_names(pb.WarningBit, r.active_warnings)} "
                    f"(raised {bit_names(pb.WarningBit, r.raised_warnings)})"
                )
                # Reports repeat, so only log changes. log() takes the lock itself
                if health != self.latest_health:
                    self.latest_health = health
                    self.log(health)
            elif stype == "gimbal_status":
                g = st.gimbal_status
                status = (f"Mode={pb.GimbalMode.Name(g.mode)} | "
                          f"Pan homing={pb.HomingPhase.Name(g.pan_homing_phase)} | "
                          f"Tilt homing={pb.HomingPhase.Name(g.tilt_homing_phase)}")
                # Also sent on every change, so log changes to see each phase
                if status != self.latest_status:
                    self.latest_status = status
                    self.log(status)
            with self.lock:
                if stype == "axis_info":
                    a = st.axis_info
                    self.stream_counts["axis"] += 1
                    self.latest_axis = (
                        f"Axis={pb.Axis.Name(a.axis)} | Angle={a.angle_deg:7.2f} deg | "
                        f"Dir={pb.MotorDirection.Name(a.motor_dir)} | PWM={a.motor_pwm}"
                    )
                elif stype == "pid_info":
                    p = st.pid_info
                    self.stream_counts["pid"] += 1
                    self.latest_pid = (
                        f"Setpt={p.setpoint:6.1f} ({p.setpoint_velocity:+6.1f}/s) Meas={p.measured:6.1f} | "
                        f"P={p.p_term:6.2f} I={p.i_term:6.2f} D={p.d_term:6.2f} | "
                        f"PID={p.output:6.2f} FF={p.feedforward:6.2f} Total={p.total_output:6.2f}"
                    )

    def prompt_and_send(self, stdscr, label: str, prompt: str, build, blank_ok: bool = False):
        """
        Every prompt works the same way: ask, build the command from what was
        typed, and send it. Anything not understood is logged with the reason
        and nothing is sent. A blank entry cancels (except where blank_ok, e.g.
        revert, where blank means pan).
        """
        val = self.prompt_input(stdscr, prompt + ":")
        if not val and not blank_ok:
            return
        try:
            cmd = build(val)
        except ValueError as e:
            self.log(f"{label}: {e} (nothing sent)")
            return
        self.send_command(cmd)

    def prompt_input(self, stdscr, prompt: str) -> str:
        """The prompt on one line and the typing on the next, so a long prompt
        still leaves room to type in an 80-column terminal."""
        h, w = stdscr.getmaxyx()
        curses.echo()
        curses.curs_set(1)
        for row in (h - 3, h - 2):
            stdscr.addstr(row, 0, " " * (w - 1))
        stdscr.addstr(h - 3, 0, prompt[:w - 1], curses.A_BOLD)
        stdscr.addstr(h - 2, 0, "> ")
        stdscr.refresh()
        # The main loop polls keys without waiting (nodelay). The prompt must
        # wait, or getstr returns at once and the typing is read as commands
        stdscr.nodelay(False)
        try:
            raw = stdscr.getstr(h - 2, 2, max(1, w - 4)).decode("utf-8", "replace").strip()
        finally:
            stdscr.nodelay(True)
            curses.noecho()
            curses.curs_set(0)
        return raw

    def run(self, stdscr):
        curses.curs_set(0)
        stdscr.nodelay(True)
        self.start_worker()

        while self.running:
            self.draw(stdscr)
            ch = stdscr.getch()
            if ch == -1:
                time.sleep(0.05)
                continue

            if ch in (ord("q"), ord("Q")):
                self.running = False
                continue

            with self.link_lock:
                picking = self.state == PICKING
            if picking:
                if ord("1") <= ch <= ord("9"):
                    self.pick(ch - ord("1"))
                continue  # Command keys do nothing while choosing a board

            if ch in (ord("d"), ord("D")):
                self.disconnect_and_pick()
            elif ch == ord("1"):
                self.send_command(pb.Command(system_action=pb.GIMBAL_ARM))
            elif ch == ord("2"):
                self.send_command(pb.Command(system_action=pb.GIMBAL_FREE))
            elif ch == ord("3"):
                self.send_command(pb.Command(system_action=pb.GIMBAL_READ))
            elif ch == ord("4"):
                self.send_command(pb.Command(system_action=pb.CONFIG_READ))
            elif ch in (ord("a"), ord("A")):
                self.send_command(pb.Command(system_action=pb.CONFIG_READ_ACTIVE))
            elif ch == ord("5"):
                self.send_command(pb.Command(system_action=pb.CONFIG_SAVE))
            elif ch == ord("0"):
                self.send_command(pb.Command(system_action=pb.HEALTH_READ))
            elif ch in (ord("h"), ord("H")):
                self.send_command(pb.Command(system_action=pb.GIMBAL_HOME))
            elif ch in (ord("m"), ord("M")):
                self.prompt_and_send(
                    stdscr, "Motion",
                    "Motion [pan|tilt] name=value (max_vel max_accel homing_vel homing_accel)",
                    motion_command)
            elif ch in (ord("r"), ord("R")):
                self.prompt_and_send(
                    stdscr, "Revert motion", "Revert motion [pan|tilt] (blank = pan)",
                    lambda val: pb.Command(motion_revert_command=pb.MotionRevertCommand(
                        axis=parse_axis_only(val))),
                    blank_ok=True)
            elif ch == ord("6"):
                self.prompt_and_send(
                    stdscr, "Setpoint", "Setpoint [pan|tilt] deg [deg/s] (e.g. '90' or 'tilt 45 10')",
                    lambda val: pb.Command(setpoint_command=parse_setpoint(val)))
            elif ch == ord("7"):
                self.prompt_and_send(
                    stdscr, "Streams",
                    "Streams: on|off, Hz, and/or name=on|off (pan_axis pan_pid tilt_axis tilt_pid status)",
                    lambda val: pb.Command(stream_command=parse_stream_command(val)))
            elif ch == ord("8"):
                self.prompt_and_send(
                    stdscr, "PID",
                    "PID [pan|tilt] name=value (kp ki kd tau kv out_min out_max int_min int_max)",
                    pid_command)
            elif ch == ord("9"):
                self.prompt_and_send(
                    stdscr, "Revert PID", "Revert PID [pan|tilt] (blank = pan)",
                    lambda val: pb.Command(pid_revert_command=pb.PidRevertCommand(
                        axis=parse_axis_only(val))),
                    blank_ok=True)

    def status_text(self) -> str:
        """The status line: what the link is doing, and any OS call it's stuck in."""
        with self.link_lock:
            state, board, target = self.state, self.board, self.target
            waited = int(time.monotonic() - self.search_started)
        if state == CONNECTED:
            text = f"CONNECTED  {board.label()}"
        elif state == SEARCHING:
            text = f"SEARCHING for {target.describe()}... {waited} s"
        else:
            text = "CONNECTION: CHOOSE A BOARD"
        stuck = self.stuck_on()
        if stuck:
            text += f"  |  waiting on the OS: {stuck}"
        return text

    def draw(self, stdscr):
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        stdscr.addstr(0, 0, "=== OHPOSSUM CONTROLS - USB CDC PROTOCOL TUI ==="[:w-1], curses.A_BOLD)

        with self.link_lock:
            state = self.state
            candidates = list(self.candidates)
        stdscr.addstr(1, 0, self.status_text()[:w-1], curses.A_REVERSE)

        if state == PICKING:
            self.draw_picker(stdscr, candidates, h, w)
            stdscr.refresh()
            return

        menu = (  # Each line fits in 80 columns
            "[1] Arm  [2] Free  [H] Home  [D] Disconnect / Change Board  [Q] Quit",
            "[3] Read State  [0] Read Health  [4] Read Saved Config  [A] Read Active Config",
            "[5] Save Config  [6] Setpoint  [7] Streams  [8] Set PID  [9] Revert PID",
            "[M] Set Motion  [R] Revert Motion",
        )
        for i, line in enumerate(menu):
            stdscr.addstr(2 + i, 0, line[:w-1])

        with self.lock:
            counts = dict(self.stream_counts)
            axis_str = self.latest_axis
            pid_str = self.latest_pid
            health_str = self.latest_health
            status_str = self.latest_status
            log_lines = list(self.logs)
            stale = self.stale

        title = "--- LAST TELEMETRY (STALE: NOT CONNECTED)" if stale else "--- LIVE TELEMETRY"
        stdscr.addstr(7, 0, f"{title} (Axis pkts: {counts['axis']} | PID pkts: {counts['pid']} | CRC Err: {counts['crc_err']}) ---"[:w-1], curses.A_BOLD)
        stdscr.addstr(8, 2, status_str[:w-3])
        stdscr.addstr(9, 2, axis_str[:w-3])
        stdscr.addstr(10, 2, pid_str[:w-3])
        stdscr.addstr(11, 2, health_str[:w-3])

        stdscr.addstr(12, 0, "--- COMMAND & ACK LOG ---"[:w-1], curses.A_BOLD)
        avail_rows = max(1, h - 14)
        for idx, line in enumerate(log_lines[-avail_rows:]):
            if 13 + idx < h - 1:
                stdscr.addstr(13 + idx, 0, line[:w-1])

        stdscr.refresh()

    def draw_picker(self, stdscr, candidates, h, w):
        if not candidates:
            stdscr.addstr(3, 0, "No gimbals found. Plug one in: it will appear here.  [Q] Quit"[:w-1])
        else:
            stdscr.addstr(3, 0, "Press a number to connect:"[:w-1])
            for i, b in enumerate(candidates[:9]):
                stdscr.addstr(5 + i, 2, f"[{i + 1}] {b.label()}"[:w-3])
            stdscr.addstr(5 + min(len(candidates), 9) + 1, 0, "[Q] Quit"[:w-1])

        with self.lock:
            log_lines = list(self.logs)
        top = 16
        if top < h - 1:
            stdscr.addstr(top - 1, 0, "--- LOG ---"[:w-1], curses.A_BOLD)
            for idx, line in enumerate(log_lines[-max(1, h - top - 1):]):
                if top + idx < h - 1:
                    stdscr.addstr(top + idx, 0, line[:w-1])


def list_boards():
    boards = matching_boards(list_ports.comports())
    if not boards:
        print("No gimbals found.")
    for b in boards:
        print(b.label())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Gimbal comms TUI. Finds the gimbal on its own and reconnects after an unplug or reset.")
    parser.add_argument("--serial", help="Only this board (its USB serial, or the start of it)")
    parser.add_argument("--port", help="Only this port name (any device), e.g. COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--list", action="store_true", help="List the gimbals found and exit")
    args = parser.parse_args()

    if args.list:
        list_boards()
        sys.exit(0)

    tui = CommsTUI(args.baud, Target(serial=args.serial, port=args.port))
    try:
        curses.wrapper(tui.run)  # Restores the terminal however it exits
    except KeyboardInterrupt:
        pass
    finally:
        if not tui.stop():
            # A serial driver call that never returns (seen on Windows after an
            # unplug): don't hang, the OS releases the port when the process ends
            stuck = tui.stuck_on() or "a serial port call"
            print(f"Still waiting on the OS ({stuck}); exiting anyway.\n"
                  "Windows can take a while longer to release the port before the process ends.",
                  flush=True)
            os._exit(0)
