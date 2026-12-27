"""
Fake boards for testing the TUI's connection handling without USB.
The fixtures that install them are in conftest.py.

Boards and their serial ports live in memory: plug, unplug and replug them on
any port name, or mark a port as held by another program. Nothing here is
specific to an OS, so the tests run the same on Windows, Linux and in the
devcontainer.
"""

import threading
import time
from types import SimpleNamespace

import serial

import comms_tui
import intcomm_pb2 as pb
from discovery import GIMBAL_PID, GIMBAL_VID


class FakeBoard:
    """One plugged-in board: bytes it sends, bytes it has received."""

    def __init__(self, port, serial_number, vid, pid):
        self.port = port
        self.serial_number = serial_number
        self.vid = vid
        self.pid = pid
        self.plugged = True
        self.to_host = bytearray()
        self.from_host = bytearray()
        self.cond = threading.Condition()

    def send(self, data: bytes):
        with self.cond:
            self.to_host += data
            self.cond.notify_all()

    def received_actions(self):
        """SystemActions the host has sent, in order."""
        frames = [f for f in bytes(self.from_host).split(b"\x00") if f]
        cmds = [comms_tui.unframe_packet(f).command for f in frames]
        return [pb.SystemAction.Name(c.system_action) for c in cmds
                if c.WhichOneof("cmd") == "system_action"]


class FakeSerial:
    """Stands in for serial.Serial on a FakeBoard."""

    def __init__(self, board, timeout):
        self.board = board
        self.timeout = timeout
        self.dtr = False
        self.rts = False

    def _check(self):
        if not self.board.plugged:
            raise serial.SerialException("device removed")

    def read(self, size):
        self._check()
        with self.board.cond:
            if not self.board.to_host:
                self.board.cond.wait(self.timeout)
            self._check()
            data = bytes(self.board.to_host[:size])
            del self.board.to_host[:size]
        return data

    def write(self, data):
        self._check()
        self.board.from_host += data
        return len(data)

    def flush(self):
        self._check()

    def reset_input_buffer(self):
        self.board.to_host.clear()

    def close(self):
        pass


class FakeUsb:
    """The host's view: plug and unplug boards, list ports, open them."""

    def __init__(self):
        self.boards = {}
        self.busy = set()  # Ports another program holds open

    def plug(self, port, serial_number, vid=GIMBAL_VID, pid=GIMBAL_PID):
        board = FakeBoard(port, serial_number, vid, pid)
        self.boards[port] = board
        return board

    def unplug(self, port):
        board = self.boards.pop(port)
        with board.cond:
            board.plugged = False
            board.cond.notify_all()

    def comports(self):
        return [SimpleNamespace(device=b.port, serial_number=b.serial_number, vid=b.vid, pid=b.pid)
                for b in self.boards.values()]

    def open(self, port, baud=115200, timeout=None):
        if port in self.busy:
            raise serial.SerialException(f"could not open port {port}: access denied")
        if port not in self.boards:
            raise serial.SerialException(f"could not open port {port}: not found")
        return FakeSerial(self.boards[port], timeout or 0.05)


def wait_for(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False
