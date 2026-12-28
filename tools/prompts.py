"""
What's typed at the TUI's prompts, turned into protobuf messages.

Every prompt follows the same rules:

- An optional axis word first: `pan`/`p` or `tilt`/`t` (any case). None means pan.
- Settings are `name=value` pairs, names in any case. Only the ones given are
  sent, so everything else stays as it is on the gimbal.
- Numbers must be finite (no nan or inf).
- Anything not understood is refused with a reason (ValueError), and nothing
  is sent.

No UI or serial code, so it can be tested on its own.
"""

import math
from typing import Dict, List, Tuple

import intcomm_pb2 as pb

AXIS_WORDS = {"p": pb.PAN, "pan": pb.PAN, "t": pb.TILT, "tilt": pb.TILT}

# Names accepted at each prompt, and the protobuf field each sets
PID_FIELDS = {
    "kp": "kp", "ki": "ki", "kd": "kd", "tau": "tau", "kv": "kv",
    "out_min": "out_lim_min", "out_max": "out_lim_max",
    "int_min": "int_lim_min", "int_max": "int_lim_max",
}
MOTION_FIELDS = {
    "max_vel": "max_vel", "max_accel": "max_accel",
    "homing_vel": "homing_vel", "homing_accel": "homing_accel",
}
STREAM_FLAGS = {
    "pan_axis": "pan_axis_stream", "pan_pid": "pan_pid_stream",
    "tilt_axis": "tilt_axis_stream", "tilt_pid": "tilt_pid_stream",
    "status": "status_stream",
}


def split_axis(text: str) -> Tuple[int, List[str]]:
    """'tilt 90' -> (TILT, ['90']). No axis word means pan."""
    parts = text.split()
    if parts and parts[0].lower() in AXIS_WORDS:
        return AXIS_WORDS[parts[0].lower()], parts[1:]
    return pb.PAN, parts


def parse_number(text: str, what: str) -> float:
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"{what}: '{text}' is not a number") from None
    if not math.isfinite(value):
        raise ValueError(f"{what}: '{text}' is not a finite number")
    return value


def parse_on_off(text: str, what: str) -> bool:
    if text.lower() in ("on", "1", "true"):
        return True
    if text.lower() in ("off", "0", "false"):
        return False
    raise ValueError(f"{what}: '{text}' is not on/off")


def parse_named(tokens: List[str], fields: Dict[str, str]) -> Dict[str, str]:
    """name=value tokens -> {field: raw value}. Names in any case; each at most once."""
    if not tokens:
        raise ValueError(f"nothing to set (use name=value with {', '.join(fields)})")
    out = {}
    for token in tokens:
        name, sep, value = token.partition("=")
        name = name.lower()
        if not sep or not value:
            raise ValueError(f"'{token}': use name=value")
        if name not in fields:
            raise ValueError(f"unknown name '{name}' (use {', '.join(fields)})")
        if fields[name] in out:
            raise ValueError(f"'{name}' given twice")
        out[fields[name]] = value
    return out


def parse_axis_only(text: str) -> int:
    """Revert prompts: blank means pan, otherwise exactly one axis word."""
    parts = text.split()
    if not parts:
        return pb.PAN
    if len(parts) == 1 and parts[0].lower() in AXIS_WORDS:
        return AXIS_WORDS[parts[0].lower()]
    raise ValueError(f"'{text}': give pan or tilt (or nothing for pan)")


def parse_pid_params(text: str) -> Tuple[int, pb.PidParams]:
    """
    '[pan|tilt] name=value ...' with names from PID_FIELDS, or the older
    positional '[pan|tilt] Kp Ki Kd [Kv]'.
    """
    axis, rest = split_axis(text)
    params = pb.PidParams()
    if rest and not any("=" in token for token in rest):
        if len(rest) not in (3, 4):
            raise ValueError("give 'Kp Ki Kd [Kv]', or name=value pairs")
        for field, value in zip(("kp", "ki", "kd", "kv"), rest):
            setattr(params, field, parse_number(value, field))
        return axis, params

    for field, value in parse_named(rest, PID_FIELDS).items():
        setattr(params, field, parse_number(value, field))
    return axis, params


def parse_motion_params(text: str) -> Tuple[int, pb.MotionParams]:
    """'[pan|tilt] name=value ...' with names from MOTION_FIELDS (deg/s, deg/s^2)."""
    axis, rest = split_axis(text)
    params = pb.MotionParams()
    for field, value in parse_named(rest, MOTION_FIELDS).items():
        setattr(params, field, parse_number(value, field))
    return axis, params


def parse_setpoint(text: str) -> pb.SetpointCommand:
    """
    '[pan|tilt] deg [deg/s]'. A setpoint is a whole new target: leaving out the
    velocity means a still target (0), never the previous velocity.
    """
    axis, rest = split_axis(text)
    if len(rest) not in (1, 2):
        raise ValueError("give an angle in degrees, and optionally a velocity in deg/s")
    sp = pb.SetpointCommand(axis=axis, setpoint=parse_number(rest[0], "angle"))
    if len(rest) == 2:
        sp.velocity = parse_number(rest[1], "velocity")
    return sp


def parse_stream_command(text: str) -> pb.StreamCommand:
    """
    Any mix of: on/off (all streaming), a rate in Hz, and name=on|off for one
    stream (names from STREAM_FLAGS).
    """
    tokens = text.split()
    if not tokens:
        raise ValueError(f"nothing to set (on/off, a rate, or name=on|off with {', '.join(STREAM_FLAGS)})")
    sc = pb.StreamCommand()
    named = [t for t in tokens if "=" in t]
    for field, value in parse_named(named, STREAM_FLAGS).items() if named else ():
        setattr(sc, field, parse_on_off(value, field))
    for token in (t for t in tokens if "=" not in t):
        if token.isdigit():
            if sc.HasField("stream_rate_hz"):
                raise ValueError("rate given twice")
            sc.stream_rate_hz = int(token)
        else:
            if sc.HasField("global_streaming"):
                raise ValueError("on/off given twice")
            sc.global_streaming = parse_on_off(token, "streaming")
    return sc
