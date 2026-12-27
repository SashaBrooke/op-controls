# Tools

Run everything from `tools/` with [uv](https://docs.astral.sh/uv/), which
installs the right Python packages for the OS (`windows-curses` on Windows
only).

| Where | TUI with a real board | Tests |
|---|---|---|
| Windows | Yes (recommended) | Yes |
| Linux | Yes | Yes |
| Devcontainer | Only on a Linux host with the serial ports passed through (see below) | Yes |

## Comms TUI

```bash
uv run comms_tui.py                 # Start in the connection view
uv run comms_tui.py --list          # List the gimbals found, then exit
uv run comms_tui.py --serial E661   # Connect straight to this board (its USB serial, or the start of it)
uv run comms_tui.py --port COM5     # Connect straight to this port name (any USB serial device)
```

**Connecting**

It starts in the connection view, which lists every gimbal found, one or
many, and updates as boards are plugged in or removed. Press a board's number
to connect. Nothing connects until you choose.

`--serial` or `--port` already names the board, so those connect straight
away without the connection view.

A gimbal is a USB serial port with IDs `2E8A:000A`. Each board reports its
chip's unique ID as its USB serial number, which is how the TUI recognises
it under any port name.

**Reconnecting**

Once connected, the session is locked to that board. After an unplug, a
reset or a reflash it reconnects to that board only, even if Windows or
Linux gives it a different port name. Other boards are ignored.

- **Logging:** a disconnect is logged once, then the status line shows how
  long it has been searching. Telemetry on screen is marked stale until it
  reconnects.
- **Commands while disconnected** are refused. They are never queued and sent
  later.
- **After reconnecting** the gimbal is FREE (losing the host disarms it), and
  the TUI reads its state and health straight away.

**`[D]` Disconnect / Change Board**, while connected or while trying to
reconnect, drops the board and goes back to the connection view. It lists
every gimbal found, including the one just dropped, and nothing reconnects
until you choose again.

**Identifying boards**

The serial number doesn't say which physical board is which. Plug them in one
at a time, note each serial (`--list`, or the status line), and label the
boards.

## Tests

```bash
uv run pytest    # From tools/
```

They use fake boards (no USB), so they run the same on Windows, Linux and in
the devcontainer. pytest is a dev dependency: `uv run` installs it.

- `test_discovery.py`: which ports count as gimbals, and when to connect,
  show the picker or keep waiting.
- `test_link.py`: the TUI's connection handling against fake boards held in
  memory: auto-connect, reconnecting after an unplug (also under a new port
  name), ignoring other boards, the picker and `[D]`, commands refused (not
  queued) while disconnected, and one log line per problem rather than a
  flood. The curses screen is not started.

## Devcontainer and USB

The tests need no USB, so they run in the devcontainer as they are. The
container keeps its Python environment at `/home/dev/.venv-tools`, so it
never clashes with a `tools/.venv` made on the host.

Running the TUI inside the container against a real board needs the board's
serial port (`/dev/ttyACM*`) inside the container, and the port reappears as a
new device after every unplug, reset or reflash:

- **Linux host:** the existing `--privileged` and `/dev/bus/usb` mount are
  enough for flashing, but the container only sees serial ports that existed
  when it started. For reconnecting to work, the container needs a live view
  of `/dev` (for example `-v /dev:/dev` in `runArgs`).
- **Windows host (WSL2, Docker Desktop):** Windows doesn't share USB with WSL
  or containers by default. It needs `usbipd-win` to attach the board to WSL,
  attaching again after every reset or reflash, and Docker Desktop containers
  still may not see it. Run the TUI on Windows instead.
