"""
The TUI's connection handling, against fake boards (see conftest.py): the
connection view, connecting to the chosen board, reconnecting to only that
board after an unplug, [D], and staying quiet while searching. The curses
screen is not started.
"""

import time

import serial

import comms_tui
import intcomm_pb2 as pb
from fake_usb import wait_for
from discovery import Target


def connected_to(tui, serial_number):
    return lambda: tui.state == comms_tui.CONNECTED and tui.board.serial == serial_number


def logs(tui):
    with tui.lock:
        return list(tui.logs)


def listed(tui, count):
    return lambda: tui.state == comms_tui.PICKING and len(tui.candidates) == count


def choose(tui, serial_number):
    tui.pick([b.serial for b in tui.candidates].index(serial_number))


def connect(usb, start_tui, port="COM5", serial_number="AAAA1111"):
    """As a user would: start, see the board listed, choose it."""
    board = usb.plug(port, serial_number)
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, serial_number)
    assert wait_for(connected_to(tui, serial_number))
    return tui, board


def unplug_and_wait(usb, tui, port="COM5"):
    usb.unplug(port)
    assert wait_for(lambda: tui.state == comms_tui.SEARCHING)


# --- Connection view ---

def test_starts_in_the_connection_view_quietly(start_tui):
    tui = start_tui()
    time.sleep(0.3)
    assert tui.state == comms_tui.PICKING
    assert tui.candidates == []
    assert logs(tui) == []


def test_a_single_board_is_listed_not_connected_to(usb, start_tui):
    board = usb.plug("COM5", "AAAA1111")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    time.sleep(0.2)
    assert tui.state == comms_tui.PICKING  # Waits for the choice
    assert board.received_actions() == []


def test_several_boards_are_listed(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.plug("COM7", "BBBB2222")
    tui = start_tui()
    assert wait_for(listed(tui, 2))
    assert [b.port for b in tui.candidates] == ["COM5", "COM7"]


def test_a_board_plugged_in_later_appears_in_the_list(usb, start_tui):
    tui = start_tui()
    time.sleep(0.1)
    usb.plug("COM5", "AAAA1111")
    assert wait_for(listed(tui, 1))


def test_the_list_drops_a_board_that_is_unplugged(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.plug("COM7", "BBBB2222")
    tui = start_tui()
    assert wait_for(listed(tui, 2))
    usb.unplug("COM5")
    assert wait_for(listed(tui, 1))


def test_other_devices_are_not_listed(usb, start_tui):
    usb.plug("COM3", "FTDI1", vid=0x0403, pid=0x6001)
    tui = start_tui()
    time.sleep(0.2)
    assert tui.state == comms_tui.PICKING
    assert tui.candidates == []


# --- Connecting ---

def test_choosing_a_board_connects_and_reads_state(usb, start_tui):
    tui, board = connect(usb, start_tui)
    assert wait_for(lambda: board.received_actions() == ["GIMBAL_READ", "HEALTH_READ"])
    assert tui.target == Target(serial="AAAA1111")
    assert not tui.stale


def test_choosing_one_of_several_connects_to_that_one(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    other = usb.plug("COM7", "BBBB2222")
    tui = start_tui()
    assert wait_for(listed(tui, 2))
    choose(tui, "BBBB2222")
    assert wait_for(connected_to(tui, "BBBB2222"))
    assert other.received_actions()[:1] == ["GIMBAL_READ"]


def test_the_report_sent_the_moment_the_port_opens_is_kept(usb, start_tui):
    # The firmware sends what was raised while nobody was connected as soon as
    # DTR rises, and only once: the TUI must not discard it
    board = usb.plug("COM5", "AAAA1111")
    report = pb.FaultReport(raised_faults=1 << pb.COMMS_LINK_LOST,
                            raised_warnings=1 << pb.COMMS_LINK_DOWN)
    board.on_open = comms_tui.frame_packet(pb.IntcommPacket(stream=pb.Stream(fault_report=report)))

    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")
    assert wait_for(lambda: "raised COMMS_LINK_LOST" in tui.latest_health)
    assert "raised COMMS_LINK_DOWN" in tui.latest_health


def test_frames_from_the_board_are_handled(usb, start_tui):
    tui, board = connect(usb, start_tui)
    status = pb.IntcommPacket(stream=pb.Stream(gimbal_status=pb.GimbalStatus(mode=pb.HOMING)))
    board.send(comms_tui.frame_packet(status))
    assert wait_for(lambda: "HOMING" in tui.latest_status)


def test_serial_given_on_the_command_line_skips_the_connection_view(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.plug("COM7", "BBBB2222")
    tui = start_tui(Target(serial="bbbb"))
    assert wait_for(connected_to(tui, "BBBB2222"))


def test_port_given_on_the_command_line_skips_the_connection_view(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.plug("COM7", "BBBB2222")
    tui = start_tui(Target(port="COM7"))
    assert wait_for(connected_to(tui, "BBBB2222"))


# --- Unplug and reconnect ---

def test_unplug_logs_once_then_searches_quietly(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    before = len(logs(tui))

    unplug_and_wait(usb, tui)
    time.sleep(0.3)  # Many search attempts

    new = logs(tui)[before:]
    assert len(new) == 1
    assert "Disconnected from COM5" in new[0]
    assert tui.stale


def test_reconnects_to_the_same_board_on_a_new_port(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    unplug_and_wait(usb, tui)

    board = usb.plug("COM9", "AAAA1111")
    assert wait_for(connected_to(tui, "AAAA1111"))
    assert tui.board.port == "COM9"
    assert wait_for(lambda: board.received_actions() == ["GIMBAL_READ", "HEALTH_READ"])


def test_commands_while_disconnected_are_refused_not_replayed(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    unplug_and_wait(usb, tui)

    tui.send_command(pb.Command(system_action=pb.GIMBAL_ARM))
    assert "Not connected: system_action not sent" in logs(tui)[-1]

    board = usb.plug("COM5", "AAAA1111")
    assert wait_for(connected_to(tui, "AAAA1111"))
    time.sleep(0.1)
    assert board.received_actions() == ["GIMBAL_READ", "HEALTH_READ"]


def test_send_failing_mid_write_drops_the_link_without_raising(usb, start_tui):
    tui, board = connect(usb, start_tui)
    board.plugged = False  # Gone, but not yet noticed by the reader
    tui.send_command(pb.Command(system_action=pb.GIMBAL_ARM))
    assert wait_for(lambda: tui.state == comms_tui.SEARCHING)


def test_other_boards_are_ignored_while_locked(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    usb.unplug("COM5")
    usb.plug("COM7", "BBBB2222")
    time.sleep(0.3)
    assert tui.state == comms_tui.SEARCHING
    assert "AAAA1111" in tui.target.describe()


# --- [D] ---

def test_disconnect_shows_every_board_and_does_not_reconnect_on_its_own(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    usb.plug("COM7", "BBBB2222")

    tui.disconnect_and_pick()
    assert wait_for(listed(tui, 2))
    time.sleep(0.2)  # The reader's failed read on the closed port must not undo this
    assert tui.state == comms_tui.PICKING

    choose(tui, "BBBB2222")
    assert wait_for(connected_to(tui, "BBBB2222"))


def test_disconnect_with_one_board_still_asks(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    tui.disconnect_and_pick()
    time.sleep(0.2)
    assert tui.state == comms_tui.PICKING
    assert len(tui.candidates) == 1


def test_disconnect_while_reconnecting_goes_back_to_the_list(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    unplug_and_wait(usb, tui)
    usb.plug("COM7", "BBBB2222")

    tui.disconnect_and_pick()
    assert wait_for(listed(tui, 1))
    assert "Stopped reconnecting to board AAAA1111" in logs(tui)[-1]

    # The original board coming back no longer reconnects on its own
    usb.plug("COM5", "AAAA1111")
    assert wait_for(listed(tui, 2))
    time.sleep(0.2)
    assert tui.state == comms_tui.PICKING


# --- Staying quiet ---

def test_port_held_by_another_program_logs_one_counting_line(usb, start_tui, monkeypatch):
    monkeypatch.setattr(comms_tui, "OPEN_ERROR_GRACE_S", 0.1)
    usb.plug("COM5", "AAAA1111")
    usb.busy.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")
    time.sleep(0.3)

    lines = logs(tui)
    assert len(lines) == 1
    assert "Can't open COM5: access denied (is another program using it?)" in lines[0]
    assert lines[0].rstrip(")").split("(x")[-1].isdigit()

    usb.busy.clear()
    assert wait_for(connected_to(tui, "AAAA1111"))


def test_port_not_ready_just_after_a_replug_is_not_logged(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    unplug_and_wait(usb, tui)
    before = len(logs(tui))

    # Windows lists the port again before it can be opened
    usb.plug("COM5", "AAAA1111")
    usb.busy.add("COM5")
    time.sleep(0.3)
    usb.busy.clear()

    assert wait_for(connected_to(tui, "AAAA1111"))
    assert not any("Can't open" in line for line in logs(tui)[before:])


def test_a_port_that_opens_but_cannot_be_configured_is_closed_again(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    unplug_and_wait(usb, tui)

    usb.plug("COM5", "AAAA1111")
    usb.fail_configure.add("COM5")
    assert wait_for(lambda: len(usb.opened) >= 3)  # The first connect, then failed tries
    failed_tries = [ser for ser in usb.opened[1:]]
    assert all(ser.closed for ser in failed_tries)  # None left holding the port

    usb.fail_configure.clear()
    assert wait_for(connected_to(tui, "AAAA1111"))


def test_open_errors_in_plain_words():
    windows_busy = serial.SerialException(
        "could not open port 'COM3': PermissionError(13, 'Access is denied.', None, 5)")
    windows_half_removed = serial.SerialException(
        "Cannot configure port, something went wrong. Original message: "
        "PermissionError(13, 'A device attached to the system is not functioning.', None, 31)")
    linux_busy = serial.SerialException("[Errno 16] could not open port /dev/ttyACM0: [Errno 16] Device or resource busy")
    linux_gone = serial.SerialException("[Errno 2] could not open port /dev/ttyACM0: [Errno 2] No such file or directory")

    assert comms_tui.describe_open_error(windows_busy) == "access denied (is another program using it?)"
    assert comms_tui.describe_open_error(windows_half_removed) == "not ready"
    assert comms_tui.describe_open_error(linux_busy) == "busy (is another program using it?)"
    assert comms_tui.describe_open_error(linux_gone) == "not ready"
    assert len(comms_tui.describe_open_error(serial.SerialException("x" * 200))) == 80


# --- Status line ---

def test_status_line_follows_the_state(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    assert tui.status_text() == "CONNECTION: CHOOSE A BOARD"

    choose(tui, "AAAA1111")
    assert wait_for(connected_to(tui, "AAAA1111"))
    assert tui.status_text() == "CONNECTED  COM5  AAAA1111"

    usb.unplug("COM5")
    assert wait_for(lambda: tui.state == comms_tui.SEARCHING)
    assert tui.status_text().startswith("SEARCHING for board AAAA1111...")

    tui.disconnect_and_pick()
    assert tui.status_text() == "CONNECTION: CHOOSE A BOARD"


def test_status_line_adds_a_stuck_call_in_every_state(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.hang_open.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")
    assert wait_for(lambda: "waiting on the OS: opening COM5" in tui.status_text(), timeout=3)
    assert tui.status_text().startswith("SEARCHING for board AAAA1111...")

    tui.disconnect_and_pick()
    assert tui.status_text().startswith("CONNECTION: CHOOSE A BOARD  |  waiting on the OS: opening COM5")

    usb.release_open.set()  # Clean up


# --- Quitting and closing ---

def test_quit_closes_the_port_on_the_worker_thread(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    ser = usb.opened[-1]
    assert tui.stop()
    assert ser.closed
    assert ser.closed_by is tui.worker  # Never closed under a read on another thread


def test_disconnect_closes_the_port_on_the_worker_thread(usb, start_tui):
    tui, _ = connect(usb, start_tui)
    ser = usb.opened[-1]
    tui.disconnect_and_pick()
    assert wait_for(lambda: ser.closed)
    assert ser.closed_by is tui.worker


def test_quit_gives_up_on_a_driver_that_never_returns(usb, start_tui):
    tui, board = connect(usb, start_tui)
    board.stuck = True
    time.sleep(0.1)  # The worker is now inside a read that won't return

    started = time.monotonic()
    assert not tui.stop(timeout=0.3)  # Reports it, rather than hanging
    assert time.monotonic() - started < 1.0

    board.unstick.set()  # Clean up: let the worker finish
    assert wait_for(lambda: not tui.worker.is_alive())


# --- A slow or stuck OS ---

def test_a_port_that_has_just_appeared_is_left_to_settle(usb, start_tui, monkeypatch):
    monkeypatch.setattr(comms_tui, "NEW_PORT_SETTLE_S", 0.4)
    tui = start_tui()
    plugged_at = time.monotonic()
    usb.plug("COM5", "AAAA1111")
    assert wait_for(listed(tui, 1))  # Listed straight away
    choose(tui, "AAAA1111")

    assert wait_for(connected_to(tui, "AAAA1111"))
    first_open = usb.open_calls[0][1]
    assert first_open - plugged_at >= 0.4  # But not opened until it had settled


def test_a_stuck_open_is_shown_and_named_on_quit(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.hang_open.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")

    assert wait_for(lambda: tui.stuck_on().startswith("opening COM5"), timeout=3)
    assert not tui.stop(timeout=0.3)
    assert tui.stuck_on().startswith("opening COM5")

    usb.release_open.set()  # Clean up
    assert wait_for(lambda: not tui.worker.is_alive())


def test_disconnect_goes_back_to_the_list_while_the_os_is_stuck_opening(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.hang_open.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")
    assert wait_for(lambda: tui.stuck_on().startswith("opening COM5"), timeout=3)

    tui.disconnect_and_pick()
    assert tui.state == comms_tui.PICKING  # At once, not when the OS answers

    # The OS finally opens it: too late, so it's closed and nothing connects
    usb.release_open.set()
    assert wait_for(lambda: usb.opened and usb.opened[-1].closed)
    time.sleep(0.2)
    assert tui.state == comms_tui.PICKING
    assert any("opened after you had moved on" in line for line in logs(tui))


def test_a_new_pick_while_the_os_is_stuck_wins_over_the_old_one(usb, start_tui):
    usb.plug("COM5", "AAAA1111")
    usb.plug("COM7", "BBBB2222")
    usb.hang_open.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 2))
    choose(tui, "AAAA1111")
    assert wait_for(lambda: tui.stuck_on().startswith("opening COM5"), timeout=3)

    tui.disconnect_and_pick()
    choose(tui, "BBBB2222")  # From the list, while COM5's open is still stuck
    usb.hang_open.clear()
    usb.release_open.set()

    assert wait_for(connected_to(tui, "BBBB2222"))
    com5 = [ser for ser in usb.opened if ser.board.port == "COM5"]
    assert com5 and all(ser.closed for ser in com5)


def test_a_slow_call_is_logged_once_it_returns(usb, start_tui, monkeypatch):
    monkeypatch.setattr(comms_tui, "SLOW_CALL_S", 0.05)
    usb.plug("COM5", "AAAA1111")
    usb.hang_open.add("COM5")
    tui = start_tui()
    assert wait_for(listed(tui, 1))
    choose(tui, "AAAA1111")
    time.sleep(0.3)
    usb.hang_open.clear()
    usb.release_open.set()

    assert wait_for(lambda: any("The OS took" in line and "opening COM5" in line for line in logs(tui)))
    assert wait_for(connected_to(tui, "AAAA1111"))


def test_repeated_messages_collapse_into_one_line():
    tui = comms_tui.CommsTUI()
    for _ in range(20):
        tui.log("RX Drop: CRC mismatch")
    tui.log("Something else")

    lines = logs(tui)
    assert len(lines) == 2
    assert lines[0].endswith("RX Drop: CRC mismatch (x20)")
