"""Fixtures that swap the real USB ports for fake boards (see fake_usb.py)."""

import threading
import time

import pytest

import comms_tui
from fake_usb import FakeUsb


@pytest.fixture
def usb(monkeypatch):
    """A fake USB bus that the TUI sees instead of the real ports."""
    fake = FakeUsb()
    monkeypatch.setattr(comms_tui.serial, "Serial", fake.open)
    monkeypatch.setattr(comms_tui.list_ports, "comports", fake.comports)
    monkeypatch.setattr(comms_tui, "SEARCH_PERIOD_S", 0.02)
    return fake


@pytest.fixture
def start_tui(usb):
    """Starts a TUI's connection worker (no curses screen). Stopped after the test."""
    started = []

    def start(target=None):
        tui = comms_tui.CommsTUI(target=target)
        started.append(tui)
        threading.Thread(target=tui.link_worker, daemon=True).start()
        return tui

    yield start

    for tui in started:
        tui.running = False
        tui._drop("test over")
    time.sleep(0.05)  # Let the workers see `running` before the fakes go
