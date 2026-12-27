"""Which ports count as gimbals, and when to connect, show the picker or wait."""

from types import SimpleNamespace

from discovery import CONNECT, PICK, WAIT, GIMBAL_PID, GIMBAL_VID, Board, Target, decide, matching_boards


def port(device, serial=None, vid=GIMBAL_VID, pid=GIMBAL_PID):
    return SimpleNamespace(device=device, serial_number=serial, vid=vid, pid=pid)


GIMBAL_A = port("COM5", "E6614103E7552F2B")
GIMBAL_B = port("COM7", "E6614864D3417C28")
OTHER_USB = port("COM3", "A1B2", vid=0x0403, pid=0x6001)  # An FTDI adapter
BLUETOOTH = port("COM4", None, vid=None, pid=None)


# --- matching_boards ---

def test_only_gimbals_are_found():
    assert matching_boards([OTHER_USB, GIMBAL_A, BLUETOOTH]) == [Board("COM5", "E6614103E7552F2B")]


def test_sorted_by_port():
    assert [b.port for b in matching_boards([GIMBAL_B, GIMBAL_A])] == ["COM5", "COM7"]


def test_serial_prefix_any_case():
    boards = matching_boards([GIMBAL_A, GIMBAL_B], Target(serial="e66148"))
    assert [b.port for b in boards] == ["COM7"]


def test_locked_board_is_found_under_a_new_port_name():
    moved = port("COM9", GIMBAL_A.serial_number)
    target = Target.for_board(Board("COM5", GIMBAL_A.serial_number))
    assert [b.port for b in matching_boards([moved, GIMBAL_B], target)] == ["COM9"]


def test_locked_board_absent_matches_nothing_else():
    target = Target.for_board(Board("COM5", GIMBAL_A.serial_number))
    assert matching_boards([GIMBAL_B, OTHER_USB], target) == []


def test_board_without_serial_is_locked_by_port():
    assert Target.for_board(Board("COM5", None)) == Target(port="COM5")


def test_port_target_allows_any_device_and_any_case():
    boards = matching_boards([OTHER_USB, GIMBAL_A], Target(port="com3"))
    assert [b.port for b in boards] == ["COM3"]


def test_linux_device_names():
    boards = matching_boards([port("/dev/ttyACM1", "E661"), port("/dev/ttyACM0", "E662")])
    assert [b.port for b in boards] == ["/dev/ttyACM0", "/dev/ttyACM1"]


# --- decide ---

def test_one_board_connects():
    assert decide([Board("COM5", "A")]) == CONNECT


def test_several_boards_ask_the_user():
    assert decide([Board("COM5", "A"), Board("COM7", "B")]) == PICK


def test_no_board_waits():
    assert decide([]) == WAIT


def test_two_boards_with_the_same_serial_ask_the_user():
    # Older firmware reported "000001" on every board: never guess between them
    same = [port("COM5", "000001"), port("COM7", "000001")]
    target = Target.for_board(Board("COM5", "000001"))
    assert decide(matching_boards(same, target)) == PICK
