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
        self.stuck = False                 # Reads never return (a hung driver)
        self.unstick = threading.Event()   # Lets a stuck read return, for clean-up
        self.to_host = bytearray()
        self.from_host = bytearray()
        self.on_open = b""  # Sent the moment a host raises DTR (as the firmware's first report)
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
    """
    Stands in for serial.Serial, including what pyserial does inside open():
    it raises DTR (if set, the default) while configuring the port, then
    clears its receive buffer. So anything the board sends the moment DTR
    rises is lost, unless DTR is only raised after open().
    """

    def __init__(self, usb):
        self.usb = usb
        self.port = None
        self.baudrate = 115200
        self.timeout = None
        self.write_timeout = None
        self.board = None
        self.is_open = False
        self.fail_configure = False
        self.closed = False
        self.closed_by = None  # The thread that closed it
        self._dtr = True       # pyserial's default
        self.rts = True

    def open(self):
        usb = self.usb
        usb.open_calls.append((self.port, time.monotonic()))
        if self.port in usb.hang_open:  # The OS not answering for a while (seen on Windows)
            usb.release_open.wait()     # Then carries on as normal
        if self.port in usb.busy:       # As Windows reports it
            raise serial.SerialException(
                f"could not open port '{self.port}': PermissionError(13, 'Access is denied.', None, 5)")
        if self.port not in usb.boards:
            raise serial.SerialException(
                f"could not open port '{self.port}': FileNotFoundError(2, 'The system cannot find the file specified.', None, 2)")
        self.board = usb.boards[self.port]
        self.fail_configure = self.port in usb.fail_configure
        self.is_open = True
        usb.opened.append(self)
        if self._dtr:
            self._dtr_rose()                 # Raised while configuring...
        with self.board.cond:
            self.board.to_host.clear()       # ...then the receive buffer is cleared

    def _dtr_rose(self):
        if self.board.on_open:
            self.board.send(self.board.on_open)  # The firmware's first report

    @property
    def dtr(self):
        return self._dtr

    @dtr.setter
    def dtr(self, value):
        if self.is_open:
            # A device still being torn down (or set up) by Windows: opens, then fails
            if self.fail_configure:
                raise serial.SerialException(
                    "Cannot configure port, something went wrong. Original message: "
                    "PermissionError(13, 'A device attached to the system is not functioning.', None, 31)")
            if value and not self._dtr:
                self._dtr_rose()
        self._dtr = value

    def _check(self):
        if not self.board.plugged:
            raise serial.SerialException("device removed")

    def read(self, size):
        if self.board.stuck:
            self.board.unstick.wait()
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
        self.closed = True
        self.closed_by = threading.current_thread()
        self.is_open = False


class FakeUsb:
    """The host's view: plug and unplug boards, list ports, open them."""

    def __init__(self):
        self.boards = {}
        self.busy = set()            # Ports another program holds open
        self.fail_configure = set()  # Ports that open but can't be configured
        self.opened = []             # Every FakeSerial handed out
        self.open_calls = []         # (port, time) for every open attempt
        self.hang_open = set()       # Ports whose open never returns (until release_open)
        self.release_open = threading.Event()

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

    def Serial(self, port=None, baudrate=115200, timeout=None, write_timeout=None):
        """serial.Serial: opens straight away if given a port, as pyserial does."""
        ser = FakeSerial(self)
        ser.port, ser.baudrate, ser.timeout, ser.write_timeout = port, baudrate, timeout, write_timeout
        if port is not None:
            ser.open()
        return ser


def wait_for(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False
