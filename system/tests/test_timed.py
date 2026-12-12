from types import SimpleNamespace

import pytest

from openpilot.system import timed


BUILD = "'1750000000 2025-06-15 17:06:40 +0200'"
GPS = 1_760_000_000


@pytest.fixture
def clock(monkeypatch):
  calls = []
  monkeypatch.setattr(timed, "subprocess", SimpleNamespace(run=lambda command, **kwargs: calls.append((command, kwargs))))
  monkeypatch.setattr(timed, "AGNOS", True)
  monkeypatch.setattr(timed, "system_time_valid", lambda: False)
  monkeypatch.setattr(timed, "time", SimpleNamespace(time=lambda: 1_700_000_000))
  return calls


def test_recover_only_after_three_consistent_samples(clock):
  recovery = timed.GpsClockRecovery(BUILD)
  for i in (0, 10):
    recovery.update((GPS + i) * 1000, i, True)
  assert not clock
  recovery.update((GPS + 20) * 1000 + 125, 20, True)
  assert clock == [(["sudo", "-n", "/usr/bin/date", "-s", "@1760000020.125"], {"check": True, "timeout": 5})]


@pytest.mark.parametrize("samples", [(0, 0, 0), (0, 10, 25), (0, 30, 40), (-100000000,) * 3, (900000000,) * 3])
def test_reject_bad_samples(clock, samples):
  recovery = timed.GpsClockRecovery(BUILD)
  for i, dt in enumerate(samples):
    recovery.update((GPS + dt) * 1000, 10 * i, True)
  assert not clock


@pytest.mark.parametrize("case", ["valid", "lost_fix", "ntp_race", "ahead", "small", "missing_build", "pc"])
def test_preserve_clock(clock, monkeypatch, case):
  recovery = timed.GpsClockRecovery(None if case == "missing_build" else BUILD)
  if case == "valid":
    monkeypatch.setattr(timed, "system_time_valid", lambda: True)
  if case == "ntp_race":
    checks = iter([False, False, False, True])
    monkeypatch.setattr(timed, "system_time_valid", lambda: next(checks))
  if case == "pc":
    monkeypatch.setattr(timed, "AGNOS", False)
  if case in ("ahead", "small"):
    monkeypatch.setattr(timed.time, "time", lambda: GPS + (50 if case == "ahead" else 15))
  for i in (0, 10, 20):
    recovery.update((GPS + i) * 1000, i, case != "lost_fix" or i != 10)
  assert not clock
