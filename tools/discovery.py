"""Finding gimbal boards among the host's serial ports.

No UI and no I/O: it works on the port list pyserial returns
(`serial.tools.list_ports.comports()`), so it can be unit tested.

A gimbal is a USB serial port with Raspberry Pi's Pico SDK CDC IDs. Each board
reports its RP2040 flash unique ID as its USB serial number, which stays the
same whatever port name the OS gives it.
"""

from dataclasses import dataclass
from typing import Iterable, List, Optional

GIMBAL_VID = 0x2E8A  # Raspberry Pi
GIMBAL_PID = 0x000A  # Pico SDK USB serial: other Pico SDK devices can share it

# What to do with the boards that match
CONNECT = "connect"  # Exactly one: connect to it
PICK = "pick"        # More than one: the user must choose
WAIT = "wait"        # None yet: keep looking


@dataclass(frozen=True)
class Board:
    port: str
    serial: Optional[str]

    def label(self) -> str:
        return f"{self.port}  {self.serial or '(no serial)'}"


@dataclass(frozen=True)
class Target:
    """What a session is locked to. Empty means any gimbal."""
    serial: Optional[str] = None  # Full serial, or a prefix
    port: Optional[str] = None    # Exact port name (any USB device)

    @staticmethod
    def for_board(board: Board) -> "Target":
        # By serial, so the same board is found under any port name. A board
        # with no serial can only be found again by its port
        return Target(serial=board.serial) if board.serial else Target(port=board.port)

    def describe(self) -> str:
        if self.port:
            return self.port
        if self.serial:
            return f"board {self.serial}"
        return "a gimbal"


def _same_port(a: str, b: str) -> bool:
    return a.casefold() == b.casefold()  # Windows: com5 is COM5


def matching_boards(ports: Iterable, target: Optional[Target] = None) -> List[Board]:
    """Boards that `target` allows, sorted by port name."""
    ports = list(ports)
    if target and target.port:
        boards = [Board(p.device, p.serial_number) for p in ports
                  if _same_port(p.device, target.port)]
    else:
        boards = [Board(p.device, p.serial_number) for p in ports
                  if p.vid == GIMBAL_VID and p.pid == GIMBAL_PID]
        if target and target.serial:
            prefix = target.serial.upper()
            boards = [b for b in boards if b.serial and b.serial.upper().startswith(prefix)]
    return sorted(boards, key=lambda b: b.port)


def decide(boards: List[Board]) -> str:
    """Never guesses: only one match connects on its own."""
    if len(boards) == 1:
        return CONNECT
    if len(boards) > 1:
        return PICK
    return WAIT
