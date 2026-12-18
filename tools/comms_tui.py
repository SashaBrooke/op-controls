#!/usr/bin/env python3
import curses
import struct
import sys
import threading
import time
from collections import deque

import serial
import intcomm_pb2 as pb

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

def split_axis(text: str):
    """'tilt 90' -> (TILT, ['90']); no axis word means pan."""
    parts = text.split()
    if parts and parts[0].lower() in ("p", "pan", "t", "tilt"):
        axis = pb.TILT if parts[0].lower().startswith("t") else pb.PAN
        return axis, parts[1:]
    return pb.PAN, parts

def pid_text(p) -> str:
    return f"Kp={p.kp:.3f} Ki={p.ki:.3f} Kd={p.kd:.3f} Kv={p.kv:.4f}"

def motion_text(m) -> str:
    return (f"vel={m.max_vel:.1f} acc={m.max_accel:.1f} "
            f"homing vel={m.homing_vel:.1f} acc={m.homing_accel:.1f}")

STREAM_FLAGS = {
    "pan_axis": "pan_axis_stream",
    "pan_pid": "pan_pid_stream",
    "tilt_axis": "tilt_axis_stream",
    "tilt_pid": "tilt_pid_stream",
    "status": "status_stream",
}

def parse_on_off(text: str) -> bool:
    if text.lower() in ("on", "1", "true"):
        return True
    if text.lower() in ("off", "0", "false"):
        return False
    raise ValueError(f"'{text}' is not on/off")

def parse_stream_command(text: str) -> pb.StreamCommand:
    """Only what is given is sent, so everything else stays as it is.
    'on'/'off' = global streaming, a number = rate (Hz), flag=on|off = one stream."""
    sc = pb.StreamCommand()
    for token in text.split():
        if "=" in token:
            name, value = token.split("=", 1)
            if name not in STREAM_FLAGS:
                raise ValueError(f"unknown stream '{name}' (use {', '.join(STREAM_FLAGS)})")
            setattr(sc, STREAM_FLAGS[name], parse_on_off(value))
        elif token.isdigit():
            sc.stream_rate_hz = int(token)
        else:
            sc.global_streaming = parse_on_off(token)
    return sc

def bit_names(enum, mask: int) -> str:
    names = [name for name, bit in enum.items() if mask >> bit & 1]
    return ",".join(names) or "none"

# --- TUI Application ---

class CommsTUI:
    def __init__(self, port: str, baud: int = 115200):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.dtr = True
        self.ser.rts = True

        self.running = True
        self.lock = threading.Lock()
        self.packet_id = 1

        self.logs = deque(maxlen=200)
        self.latest_axis = "No AxisInfo stream received yet"
        self.latest_pid = "No PidInfo stream received yet"
        self.latest_health = "No FaultReport received yet"
        self.latest_status = "No GimbalStatus received yet"
        self.stream_counts = {"axis": 0, "pid": 0, "crc_err": 0}

    def log(self, msg: str):
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.logs.append(f"[{ts}] {msg}")

    def send_command(self, cmd: pb.Command):
        cmd.packet_id = self.packet_id
        self.packet_id += 1
        pkt = pb.IntcommPacket(command=cmd)
        wire = frame_packet(pkt)
        self.ser.write(wire)
        self.ser.flush()
        self.log(f"TX Command (id={cmd.packet_id}, type={cmd.WhichOneof('cmd')})")

    def rx_worker(self):
        buf = bytearray()
        while self.running:
            try:
                chunk = self.ser.read(256)
                if not chunk:
                    continue
                for b in chunk:
                    if b == 0x00:
                        if buf:
                            self._handle_frame(bytes(buf))
                            buf.clear()
                    else:
                        buf.append(b)
            except Exception as e:
                self.log(f"RX Serial Error: {e}")
                time.sleep(0.2)

    def _handle_frame(self, frame: bytes):
        try:
            pkt = unframe_packet(frame)
        except Exception as e:
            with self.lock:
                self.stream_counts["crc_err"] += 1
            self.log(f"RX Drop: {e}")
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

    def prompt_input(self, stdscr, prompt: str) -> str:
        h, w = stdscr.getmaxyx()
        curses.echo()
        curses.curs_set(1)
        stdscr.addstr(h - 2, 0, " " * (w - 1))
        stdscr.addstr(h - 2, 0, prompt, curses.A_BOLD)
        stdscr.refresh()
        raw = stdscr.getstr(h - 2, len(prompt), 40).decode("utf-8").strip()
        curses.noecho()
        curses.curs_set(0)
        return raw

    def run(self, stdscr):
        curses.curs_set(0)
        stdscr.nodelay(True)
        rx_thread = threading.Thread(target=self.rx_worker, daemon=True)
        rx_thread.start()
        self.log(f"Connected to {self.ser.port}")

        while self.running:
            self.draw(stdscr)
            ch = stdscr.getch()
            if ch == -1:
                time.sleep(0.05)
                continue

            if ch in (ord("q"), ord("Q")):
                self.running = False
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
                val = self.prompt_input(
                    stdscr, "Motion [pan|tilt] name=value ... (max_vel max_accel homing_vel homing_accel): ")
                if val:
                    try:
                        axis, rest = split_axis(val)
                        params = pb.MotionParams()
                        for item in rest:
                            name, value = item.split("=")
                            setattr(params, name, float(value))
                        self.send_command(pb.Command(
                            motion_set_command=pb.MotionSetCommand(axis=axis, params=params)))
                    except (ValueError, AttributeError):
                        self.log("Use e.g. 'max_vel=90 homing_vel=30' (deg/s, deg/s^2)")
            elif ch in (ord("r"), ord("R")):
                val = self.prompt_input(stdscr, "Revert motion [pan|tilt] (blank = pan): ")
                axis, _ = split_axis(val)
                self.send_command(pb.Command(
                    motion_revert_command=pb.MotionRevertCommand(axis=axis)))
            elif ch == ord("6"):
                val = self.prompt_input(stdscr, "Setpoint [pan|tilt] deg [deg/s] (e.g. '90' or 'tilt 45 10'): ")
                if val:
                    try:
                        axis, rest = split_axis(val)
                        sp = pb.SetpointCommand(axis=axis, setpoint=float(rest[0]))
                        if len(rest) > 1:
                            sp.velocity = float(rest[1])
                        cmd = pb.Command(setpoint_command=sp)
                        self.send_command(cmd)
                    except (ValueError, IndexError):
                        self.log("Invalid setpoint")
            elif ch == ord("7"):
                val = self.prompt_input(
                    stdscr, "Stream: on|off, Hz, and/or flag=on|off (e.g. 'on 50 pan_pid=on status=off'): ")
                if val:
                    try:
                        self.send_command(pb.Command(stream_command=parse_stream_command(val)))
                    except ValueError as e:
                        self.log(f"Stream: {e}")
            elif ch == ord("8"):
                val = self.prompt_input(stdscr, "Set PID [pan|tilt] 'Kp Ki Kd [Kv]' (e.g. '2.5 0.1 0.05'): ")
                if val:
                    try:
                        axis, rest = split_axis(val)
                        gains = list(map(float, rest))
                        if len(gains) not in (3, 4):
                            raise ValueError
                        params = pb.PidParams(kp=gains[0], ki=gains[1], kd=gains[2])
                        if len(gains) == 4:
                            params.kv = gains[3]
                        cmd = pb.Command(pid_set_command=pb.PidSetCommand(axis=axis, params=params))
                        self.send_command(cmd)
                    except ValueError:
                        self.log("Enter 3 or 4 numbers separated by spaces")
            elif ch == ord("9"):
                val = self.prompt_input(stdscr, "Revert PID [pan|tilt] (blank = pan): ")
                axis, _ = split_axis(val)
                cmd = pb.Command(pid_revert_command=pb.PidRevertCommand(axis=axis))
                self.send_command(cmd)

        self.ser.close()

    def draw(self, stdscr):
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        stdscr.addstr(0, 0, "=== OHPOSSUM CONTROLS - USB CDC PROTOCOL TUI ==="[:w-1], curses.A_BOLD)
        menu = (
            "[1] Arm  [2] Free  [3] Read State  [4] Read Saved Config  [A] Read Active Config  [5] Save Config\n"
            "[6] Setpoint  [7] Stream On/Off + Hz  [8] Set PID  [9] Revert PID  [0] Read Health\n"
            "[H] Home  [M] Set Motion  [R] Revert Motion  [Q] Quit"
        )
        stdscr.addstr(2, 0, menu)

        with self.lock:
            counts = dict(self.stream_counts)
            axis_str = self.latest_axis
            pid_str = self.latest_pid
            health_str = self.latest_health
            status_str = self.latest_status
            log_lines = list(self.logs)

        stdscr.addstr(6, 0, f"--- LIVE TELEMETRY (Axis pkts: {counts['axis']} | PID pkts: {counts['pid']} | CRC Err: {counts['crc_err']}) ---"[:w-1], curses.A_BOLD)
        stdscr.addstr(7, 2, status_str[:w-3])
        stdscr.addstr(8, 2, axis_str[:w-3])
        stdscr.addstr(9, 2, pid_str[:w-3])
        stdscr.addstr(10, 2, health_str[:w-3])

        stdscr.addstr(11, 0, "--- COMMAND & ACK LOG ---"[:w-1], curses.A_BOLD)
        avail_rows = max(1, h - 13)
        for idx, line in enumerate(log_lines[-avail_rows:]):
            if 12 + idx < h - 1:
                stdscr.addstr(12 + idx, 0, line[:w-1])

        stdscr.refresh()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: uv run comms_tui.py <COM_PORT> [BAUD]")
        sys.exit(1)

    port = sys.argv[1]
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    tui = CommsTUI(port, baud)
    try:
        curses.wrapper(tui.run)
    finally:
        tui.running = False
        if getattr(tui, "ser", None) and tui.ser.is_open:
            tui.ser.close()
