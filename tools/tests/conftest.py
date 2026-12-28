"""Fixtures that swap the real USB ports for fake boards (see fake_usb.py)."""

import pytest

import comms_tui
from fake_usb import FakeUsb


@pytest.fixture
def usb(monkeypatch):
    """A fake USB bus that the TUI sees instead of the real ports."""
    fake = FakeUsb()
    monkeypatch.setattr(comms_tui.serial, "Serial", fake.Serial)
    monkeypatch.setattr(comms_tui.list_ports, "comports", fake.comports)
    monkeypatch.setattr(comms_tui, "SEARCH_PERIOD_S", 0.02)
    monkeypatch.setattr(comms_tui, "NEW_PORT_SETTLE_S", 0.0)  # Tests that need it set their own
    return fake


@pytest.fixture
def start_tui(usb):
    """Starts a TUI's connection worker (no curses screen). Stopped after the test."""
    started = []

    def start(target=None):
        tui = comms_tui.CommsTUI(target=target)
        started.append(tui)
        tui.start_worker()
        return tui

    yield start

    for tui in started:
        assert tui.stop(), "worker did not stop"
