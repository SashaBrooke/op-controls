"""
What's typed at the TUI's prompts. Every prompt follows the same rules (see
prompts.py): optional axis word, name=value in any case, only what's given is
sent, finite numbers only, and anything not understood is refused.
"""

import pytest

import intcomm_pb2 as pb
from prompts import (parse_axis_only, parse_motion_params, parse_pid_params,
                     parse_setpoint, parse_stream_command)


def sent(msg):
    """The fields that will go on the wire."""
    return {f.name: v for f, v in msg.ListFields()}


# --- Rules shared by the name=value prompts (PID, motion) ---

NAMED = [
    (parse_pid_params, "kd", "kd"),
    (parse_motion_params, "max_vel", "max_vel"),
]


@pytest.mark.parametrize("parse, name, field", NAMED)
def test_only_the_values_given_are_sent(parse, name, field):
    axis, params = parse(f"{name}=1.5")
    assert axis == pb.PAN
    assert sent(params) == {field: pytest.approx(1.5)}


@pytest.mark.parametrize("parse, name, field", NAMED)
def test_names_and_axis_words_in_any_case(parse, name, field):
    axis, params = parse(f"TILT {name.upper()}=2")
    assert axis == pb.TILT
    assert sent(params) == {field: pytest.approx(2)}


@pytest.mark.parametrize("parse, name, field", NAMED)
def test_short_axis_words(parse, name, field):
    assert parse(f"t {name}=1")[0] == pb.TILT
    assert parse(f"p {name}=1")[0] == pb.PAN


@pytest.mark.parametrize("parse, name, field", NAMED)
def test_a_zero_is_still_sent(parse, name, field):
    _, params = parse(f"{name}=0")
    assert params.HasField(field)


@pytest.mark.parametrize("parse, name, field", NAMED)
@pytest.mark.parametrize("bad", [
    "", "pan", "bogus=1", "{name}", "{name}=", "{name}=abc",
    "{name}=nan", "{name}=inf", "{name}=1 {name}=2",
])
def test_bad_input_is_refused(parse, name, field, bad):
    with pytest.raises(ValueError):
        parse(bad.format(name=name))


# --- PID ---

def test_every_pid_name_maps_to_its_field():
    _, params = parse_pid_params(
        "kp=0.3 ki=0.5 kd=0.008 tau=0.015 kv=0.02 out_min=-100 out_max=100 int_min=-20 int_max=20")
    assert sent(params) == pytest.approx({
        "kp": 0.3, "ki": 0.5, "kd": 0.008, "tau": 0.015, "kv": 0.02,
        "out_lim_min": -100, "out_lim_max": 100, "int_lim_min": -20, "int_lim_max": 20,
    })


def test_positional_gains_still_work():
    _, params = parse_pid_params("0.3 0 0.008")
    assert sent(params) == pytest.approx({"kp": 0.3, "ki": 0.0, "kd": 0.008})
    _, params = parse_pid_params("pan 0.3 0 0.008 0.02")
    assert sent(params)["kv"] == pytest.approx(0.02)


@pytest.mark.parametrize("bad", ["0.3 0", "0.3 0 0 0 0", "0.3 kd=1", "0.3 nan 0"])
def test_bad_positional_gains_are_refused(bad):
    with pytest.raises(ValueError):
        parse_pid_params(bad)


# --- Motion ---

def test_every_motion_name_maps_to_its_field():
    _, params = parse_motion_params("max_vel=90 max_accel=180 homing_vel=15 homing_accel=30")
    assert sent(params) == pytest.approx({
        "max_vel": 90, "max_accel": 180, "homing_vel": 15, "homing_accel": 30})


# --- Setpoint: a whole new target, not a partial update ---

def test_setpoint_without_velocity_is_a_still_target():
    sp = parse_setpoint("90")
    assert sp.axis == pb.PAN and sp.setpoint == pytest.approx(90)
    assert not sp.HasField("velocity")  # The firmware takes absent as 0


def test_setpoint_with_velocity_and_axis():
    sp = parse_setpoint("tilt 45 -10")
    assert sp.axis == pb.TILT
    assert (sp.setpoint, sp.velocity) == (pytest.approx(45), pytest.approx(-10))


@pytest.mark.parametrize("bad", ["", "tilt", "abc", "90 abc", "90 10 5", "nan", "90 inf"])
def test_bad_setpoints_are_refused(bad):
    with pytest.raises(ValueError):
        parse_setpoint(bad)


# --- Streams ---

def test_stream_settings_set_only_what_is_given():
    assert sent(parse_stream_command("pan_pid=on status=off")) == {
        "pan_pid_stream": True, "status_stream": False}
    assert sent(parse_stream_command("on 50")) == {"global_streaming": True, "stream_rate_hz": 50}


def test_stream_names_in_any_case():
    assert sent(parse_stream_command("PAN_PID=ON Off")) == {
        "pan_pid_stream": True, "global_streaming": False}


@pytest.mark.parametrize("bad", ["", "pan_motor=on", "pan_pid=maybe", "pan_pid=", "maybe",
                                 "on off", "50 60", "pan_pid=on pan_pid=off"])
def test_bad_stream_settings_are_refused(bad):
    with pytest.raises(ValueError):
        parse_stream_command(bad)


# --- Revert: whole saved set for one axis ---

@pytest.mark.parametrize("text, axis", [("", pb.PAN), ("pan", pb.PAN), ("TILT", pb.TILT), ("t", pb.TILT)])
def test_revert_axis(text, axis):
    assert parse_axis_only(text) == axis


@pytest.mark.parametrize("bad", ["tlt", "pan tilt", "kp=1"])
def test_revert_refuses_anything_but_an_axis(bad):
    # A typo must not quietly revert pan
    with pytest.raises(ValueError):
        parse_axis_only(bad)
