"""State-machine tests for the guided HRR torque calibration process (no Panda needed)."""

import dataclasses
import json
import sys
import threading
import time
import types

import pytest

from openpilot.selfdrive.debug import hrr_torque_calibd as calibd
from openpilot.selfdrive.debug import hrr_torque_calibrate as cal

ORIGINAL = cal.ConfigStatus(dly=45, zero_offset=-3, angle_offset=0, dirty=False, applied=True,
                            save_succeeded=False, last_command=0, counter=1)


class FakeParams:
  def __init__(self) -> None:
    self.values: dict[str, str] = {}
    self.lock = threading.Lock()

  def get(self, key):
    with self.lock:
      return self.values.get(key)

  def put(self, key, value):
    with self.lock:
      self.values[key] = value

  def remove(self, key):
    with self.lock:
      self.values.pop(key, None)

  def status(self) -> dict:
    raw = self.get(calibd.STATUS_PARAM)
    status: dict = json.loads(raw) if raw else {}
    return status


class FakePanda:
  SAFETY_ALLOUTPUT = 17
  SAFETY_SILENT = 0

  def __init__(self) -> None:
    self.calls: list[tuple] = []

  def __getattr__(self, name):
    return lambda *args: self.calls.append((name, *args))


class FakeSession:
  instances: list["FakeSession"] = []

  def __init__(self, panda, *args) -> None:
    self.abort_event = threading.Event()
    self.safety_event = threading.Event()
    self.applied: list[tuple[int, int]] = []
    self.saved = False
    self.shut_down = False
    self.dirty = False
    self.eps_at_start = "ok"
    self.eps_warnings: list[str] = []
    self.on_eps_warning = None
    FakeSession.instances.append(self)

  def check_eps_ready(self):
    if self.eps_at_start == "hard_fault":
      raise cal.EpsHardFault(cal.EPS_HARD_FAULT_TEXT)

  def start(self):
    pass

  def request_abort(self):
    self.abort_event.set()
    self.safety_event.set()

  def wait_initial_status(self, on_waiting=None):
    # One unsuccessful startup window, like an ignition that is still off.
    while True:
      if self.abort_event.is_set():
        raise cal.CalibrationAborted("startup aborted while waiting for CAN/HRR traffic")
      if not on_waiting("No CAN traffic", "Turn the ignition ON."):
        raise cal.CalibrationAborted("timeout")
      if not getattr(self, "hold_waiting", False):
        return dataclasses.replace(ORIGINAL, dirty=self.dirty)
      time.sleep(0.05)

  def apply_pair(self, dly, zero):
    self.applied.append((dly, zero))

  def save_current(self):
    self.saved = True
    dly, zero = self.applied[-1]
    return cal.ConfigStatus(dly, zero, 0, False, True, True, 9, 2)

  def shutdown(self):
    self.shut_down = True


def fake_run_calibration(session, original, dly_start, dly_offset, args, observer=None):
  observer.stage("DLY sweep 1/3", 0.1)
  print("  some measurement line")
  zero = cal.Measurement("validation_refit", 47, -5, 0, 100, 0.4, 0.3, 2.0, 1.9, 9, 2.0)
  winner = cal.CalibrationResult(zero, None)
  fake_run_calibration.args = args
  observer.recommendation(winner, [], dly_start - dly_offset, dly_start + dly_offset)
  observer.stage("Done", 1.0)
  return winner, []


@pytest.fixture
def harness(monkeypatch):
  FakeSession.instances.clear()
  panda_module = types.ModuleType("panda")
  panda_module.Panda = FakePanda
  monkeypatch.setitem(sys.modules, "panda", panda_module)
  monkeypatch.setattr(calibd, "open_panda", lambda timeout: FakePanda())
  monkeypatch.setattr(calibd.cal, "CalibrationSession", FakeSession)
  monkeypatch.setattr(calibd.cal, "run_calibration", fake_run_calibration)
  monkeypatch.setattr(calibd, "DECISION_TIMEOUT_S", 5.0)
  params = FakeParams()
  params.put(calibd.REQUEST_PARAM, "1")
  return params


def run_with_ui(params, script, *, dirty=False, hold_waiting=False, eps_at_start="ok"):
  """Run the daemon's main loop while a fake UI answers each state once."""
  original_init = FakeSession.__init__

  def init(self, *args):
    original_init(self, *args)
    self.dirty = dirty
    self.hold_waiting = hold_waiting
    self.eps_at_start = eps_at_start

  FakeSession.__init__ = init
  done = threading.Event()
  answered: set[str] = set()

  def ui():
    while not done.is_set():
      state = params.status().get("state")
      if state in script and state not in answered:
        answered.add(state)
        params.put(calibd.COMMAND_PARAM, json.dumps(script[state]))
      time.sleep(0.02)

  thread = threading.Thread(target=ui, daemon=True)
  thread.start()
  writer = calibd.StatusWriter(params, None)
  try:
    calibd.run(params, writer, calibd.CommandReader(params))
    return None
  except Exception as error:
    return error
  finally:
    done.set()
    thread.join(timeout=1.0)
    FakeSession.__init__ = original_init


def test_default_run_saves_recommendation(harness):
  error = run_with_ui(harness, {"ready": {"cmd": "start", "dly_start": 45}, "result": {"cmd": "save"}})
  assert error is None
  status = harness.status()
  assert status["state"] == "done" and status["saved"] is True
  assert status["result"]["dly"] == 47 and status["result"]["zero"] == -5
  session = FakeSession.instances[-1]
  assert session.saved and session.applied == [(47, -5)]  # no restore after a save
  assert session.shut_down
  args = fake_run_calibration.args
  assert (args.dly_start, args.dly_offset, args.validation_torque) == (45, 5, 100)


def test_advanced_options_are_passed_through(harness):
  start = {"cmd": "start", "dly_start": 50, "dly_offset": 8, "validation_torque": 150}
  assert run_with_ui(harness, {"ready": start, "result": {"cmd": "discard"}}) is None
  args = fake_run_calibration.args
  assert (args.dly_start, args.dly_offset, args.validation_torque) == (50, 8, 150)


def test_discard_restores_original(harness):
  assert run_with_ui(harness, {"ready": {"cmd": "start"}, "result": {"cmd": "discard"}}) is None
  session = FakeSession.instances[-1]
  assert not session.saved
  assert session.applied == [(ORIGINAL.dly, ORIGINAL.zero_offset)]
  assert harness.status()["saved"] is False


def test_cancel_before_start_aborts_without_touching_hrr(harness):
  error = run_with_ui(harness, {"ready": {"cmd": "abort"}})
  assert isinstance(error, cal.CalibrationAborted)
  session = FakeSession.instances[-1]
  assert session.applied == [(ORIGINAL.dly, ORIGINAL.zero_offset)]
  assert not session.saved


def test_cancel_while_waiting_for_ignition(harness):
  error = run_with_ui(harness, {"waiting_hrr": {"cmd": "abort"}}, hold_waiting=True)
  assert isinstance(error, cal.CalibrationAborted)
  session = FakeSession.instances[-1]
  assert session.applied == []  # the HRR was never reached
  assert session.shut_down


def test_dirty_hrr_needs_explicit_permission(harness):
  error = run_with_ui(harness, {"ready": {"cmd": "start"}}, dirty=True)
  assert isinstance(error, RuntimeError) and "unsaved" in str(error)


def test_manual_values_are_saved_without_a_sweep(harness):
  fake_run_calibration.args = None
  error = run_with_ui(harness, {"ready": {"cmd": "manual", "dly": 52, "zero": -14}})
  assert error is None
  session = FakeSession.instances[-1]
  assert session.saved and session.applied == [(52, -14)]  # no restore afterwards
  assert fake_run_calibration.args is None
  status = harness.status()
  assert status["state"] == "done" and status["saved"] is True and "52" in status["message"]


def test_manual_out_of_range_does_not_save(harness):
  error = run_with_ui(harness, {"ready": {"cmd": "manual", "dly": 52, "zero": 200}})
  assert isinstance(error, ValueError)
  session = FakeSession.instances[-1]
  assert not session.saved
  assert session.applied == [(ORIGINAL.dly, ORIGINAL.zero_offset)]


def test_eps_hard_fault_at_connect_stops_before_ready(harness):
  error = run_with_ui(harness, {"ready": {"cmd": "start"}}, eps_at_start="hard_fault")
  assert isinstance(error, cal.EpsHardFault)
  session = FakeSession.instances[-1]
  assert not session.saved
  assert harness.status()["state"] != "ready"


def test_eps_warning_is_published(harness):
  writer = calibd.StatusWriter(harness, None)
  writer.warning("Intermittent EPS fault: assist suspended")
  warnings = harness.status()["warnings"]
  assert len(warnings) == 1 and warnings[0].endswith("Intermittent EPS fault: assist suspended")


class CanFeedPanda:
  """Panda stand-in that delivers a scripted list of 0x260 frames once."""

  def __init__(self, payloads):
    self.frames = [(0x260, 0, bytes.fromhex(p), 0) for p in payloads]

  def can_recv(self):
    frames, self.frames = self.frames, []
    return frames


def monitor(payloads, gap_s=0.0):
  session = cal.CalibrationSession(CanFeedPanda([]), 2, 0, 100.0, 600, 0.02, 10)
  session.on_eps_warning = lambda message: None
  for payload in payloads:
    session.panda.frames = [(0x260, 0, bytes.fromhex(payload), 0)]
    # Run the real monitor loop until it has drained this frame, then stop it.
    threading.Timer(0.02, session.stop_event.set).start()
    session._monitor_loop()
    session.stop_event.clear()
    if gap_s:
      for state in session.eps_last_seen:
        session.eps_last_seen[state] -= gap_s
  return session


def test_flagged_frames_are_excluded_and_warned():
  session = monitor(["8800050000fffef4", "8a0000000002655b", "8800c5000001d78f", "9800a2000000cf73"])
  assert len(session.samples) == 2  # only the two 0x88 frames carry torque
  assert session.eps_warnings == [cal.EPS_WARNING_TEXT["pending"], cal.EPS_WARNING_TEXT["intermittent"]]
  assert not session.eps_hard_fault and not session.safety_event.is_set()


def test_pending_flicker_counts_as_one_warning_per_episode():
  assert len(monitor(["8a00000000000000", "8800000000000000", "8a00000000000000"]).eps_warnings) == 1
  assert len(monitor(["8a00000000000000", "8800000000000000", "8a00000000000000"], gap_s=2.0).eps_warnings) == 2


def test_hard_fault_trips_the_safety_stop():
  session = monitor(["8800050000fffef4", "9e00000000000008"])
  assert session.eps_hard_fault and session.safety_event.is_set()
  with pytest.raises(cal.EpsHardFault):
    session.raise_if_stopped()
  with pytest.raises(cal.EpsHardFault):
    session.check_eps_ready(timeout=0.1)


def test_key_off_pattern_is_not_a_hard_fault():
  session = monitor(["0800030000000075", "0e00000000000078"])
  assert not session.eps_hard_fault and session.eps_warnings == []
  with pytest.raises(RuntimeError, match="EPS reports off"):
    session.check_eps_ready(timeout=0.1)


@pytest.mark.parametrize("command", [
  {"cmd": "start", "dly_start": 200},
  {"cmd": "start", "dly_offset": 50},
  {"cmd": "start", "validation_torque": 500},
])
def test_start_limits(command):
  with pytest.raises(ValueError):
    calibd.parse_start(command, 45)


def test_main_always_releases_the_panda(harness, monkeypatch, tmp_path):
  monkeypatch.setattr(calibd, "Params", lambda: harness)
  monkeypatch.setattr(calibd, "log_dir", lambda: tmp_path)

  def boom(*args):
    raise RuntimeError("no panda")

  monkeypatch.setattr(calibd, "open_panda", boom)
  calibd.main()
  assert harness.get(calibd.REQUEST_PARAM) is None  # manager restarts pandad
  status = harness.status()
  assert status["state"] == "error" and "no panda" in status["message"]
  assert list(tmp_path.glob("torque_*.log"))
