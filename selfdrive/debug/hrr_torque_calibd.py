#!/usr/bin/env python3
"""Guided HRR torque calibration (DLY + SVEC_ZERO_OFFSET) driven by the device Settings UI.

Manager runs this process instead of pandad while the `HrrTorqueCalibration` param is set, so it
owns the Panda exactly like `hrr_torque_calibrate.py` does when run by hand. The UI and this
process talk through three params:

* `HrrTorqueCalibration`        set by the UI to request a session, removed here when finished
* `HrrTorqueCalibrationCommand` JSON command from the UI, consumed (removed) here
* `HrrTorqueCalibrationStatus`  JSON status written here, read by the UI

States: starting -> waiting_hrr -> ready -> running -> result -> (saving) -> done/aborted/error.
Nothing is written to HRR flash unless the UI sends `save` while in the `result` state; every other
exit restores the original active DLY/zero pair.
"""

from __future__ import annotations

from collections import deque
import contextlib
import io
import json
from pathlib import Path
import threading
import time
import traceback
from types import SimpleNamespace
from typing import Any

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.debug import hrr_can_test as hrr
from openpilot.selfdrive.debug import hrr_torque_calibrate as cal

REQUEST_PARAM = "HrrTorqueCalibration"
COMMAND_PARAM = "HrrTorqueCalibrationCommand"
STATUS_PARAM = "HrrTorqueCalibrationStatus"

DEFAULT_DLY_OFFSET = 5
DEFAULT_VALIDATION_TORQUE = 100
MAX_UI_DLY_OFFSET = 20
MAX_UI_VALIDATION_TORQUE = 300

PANDA_OPEN_TIMEOUT_S = 30.0
HRR_STATUS_TIMEOUT_S = 300.0
DECISION_TIMEOUT_S = 600.0
LOG_TAIL_LINES = 8


def calibration_args(dly_start: int, dly_offset: int, validation_torque: int) -> SimpleNamespace:
  """The CLI defaults from hrr_torque_calibrate.main(), with the three guided choices filled in."""
  return SimpleNamespace(
    bus=2, torque_bus=0, dly_start=dly_start, dly_offset=dly_offset,
    zero_limit=hrr.SVEC_ZERO_OFFSET_MAX_TENTHS_DEG, zero_probe=5, zero_iterations=4,
    zero_mean_tolerance=3.0, settle_time=0.75, sample_time=1.5, validation_time=5.0,
    validation_torque=validation_torque, load_sample_time=1.5, transition_step_time=0.02,
    torque_ramp_step=10, finalists=3, noise_weight=1.0, max_driver_torque=600,
    rate_hz=hrr.DEFAULT_RATE_HZ,
  )


def parse_start(command: dict[str, Any], current_dly: int) -> tuple[int, int, int, bool]:
  """Validate a UI start command; returns (dly_start, dly_offset, validation_torque, allow_dirty)."""
  dly_start = int(command.get("dly_start", current_dly))
  dly_offset = int(command.get("dly_offset", DEFAULT_DLY_OFFSET))
  torque = int(command.get("validation_torque", DEFAULT_VALIDATION_TORQUE))
  if not 0 <= dly_start <= hrr.MAX_DLY_SAMPLES:
    raise ValueError(f"DLY centre must be within 0..{hrr.MAX_DLY_SAMPLES}")
  if not 0 <= dly_offset <= MAX_UI_DLY_OFFSET:
    raise ValueError(f"DLY sweep offset must be within 0..{MAX_UI_DLY_OFFSET}")
  if not 0 <= torque <= MAX_UI_VALIDATION_TORQUE:
    raise ValueError(f"validation torque must be within 0..{MAX_UI_VALIDATION_TORQUE} Ncm")
  return dly_start, dly_offset, torque, bool(command.get("allow_dirty", False))


def parse_manual(command: dict[str, Any]) -> tuple[int, int]:
  """Validate a UI manual-entry command; returns (dly, zero_offset in tenths of a degree)."""
  dly = int(command["dly"])
  zero = int(command["zero"])
  if not 0 <= dly <= hrr.MAX_DLY_SAMPLES:
    raise ValueError(f"DLY must be within 0..{hrr.MAX_DLY_SAMPLES}")
  if not -hrr.SVEC_ZERO_OFFSET_MAX_TENTHS_DEG <= zero <= hrr.SVEC_ZERO_OFFSET_MAX_TENTHS_DEG:
    raise ValueError(f"zero offset must be within +/-{hrr.SVEC_ZERO_OFFSET_MAX_TENTHS_DEG} tenths of a degree")
  return dly, zero


def log_dir() -> Path:
  base = Path("/data/media/0") if Path("/data/media/0").is_dir() else Path.home() / ".comma"
  return base / "hrr_calibration"


class StatusWriter:
  """Collects calibration output and publishes it as the status param."""

  def __init__(self, params: Params, log_path: Path | None) -> None:
    self.params = params
    self.lock = threading.Lock()
    self.status: dict[str, Any] = {"state": "starting", "message": "Stopping pandad and opening the Panda",
                                   "hint": "", "progress": 0.0, "stage": "", "log": []}
    self.tail: deque[str] = deque(maxlen=LOG_TAIL_LINES)
    self.log_file = None
    if log_path is not None:
      try:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_file = open(log_path, "a", buffering=1)
        self.status["log_path"] = str(log_path)
      except OSError:
        cloudlog.exception("hrr_torque_calibd: cannot open log file")
    self.publish()

  def publish(self) -> None:
    with self.lock:
      self.status["log"] = list(self.tail)
      self.status["updated"] = time.time()
      self.params.put(STATUS_PARAM, json.dumps(self.status))

  def update(self, **fields: Any) -> None:
    with self.lock:
      self.status.update(fields)
    self.publish()

  def line(self, text: str) -> None:
    text = text.rstrip()
    if self.log_file is not None:
      self.log_file.write(text + "\n")
    if text.strip():
      with self.lock:
        self.tail.append(text.strip())
      self.publish()

  # CalibrationObserver
  def stage(self, text: str, fraction: float) -> None:
    self.update(stage=text, progress=round(max(0.0, min(1.0, fraction)), 3))

  def recommendation(self, winner: cal.CalibrationResult, cautions: list[str], dly_low: int, dly_high: int) -> None:
    result: dict[str, Any] = {
      "dly": winner.zero.dly, "zero": winner.zero.zero_offset,
      "zero_mean": round(winner.zero.mean, 2), "zero_std": round(winner.zero.std, 2),
      "dly_low": dly_low, "dly_high": dly_high, "cautions": cautions,
    }
    if winner.loaded is not None:
      result.update(response=round(winner.loaded.odd_response, 2), asymmetry=round(winner.loaded.asymmetry_percent, 1),
                    return_rms=round(winner.loaded.return_rms, 2))
    self.update(result=result)

  def warning(self, message: str) -> None:
    """EPS warning from the session's monitor thread; shown in amber while the run continues."""
    print(f"WARNING: {message}")
    with self.lock:
      warnings = self.status.setdefault("warnings", [])
      warnings.append(f"{time.strftime('%H:%M:%S')} {message}")
      del warnings[:-20]
    self.publish()

  def close(self) -> None:
    if self.log_file is not None:
      self.log_file.close()


class _LineStream(io.StringIO):
  """stdout replacement that forwards complete lines from the calibration code to the status."""

  def __init__(self, writer: StatusWriter) -> None:
    self.writer = writer
    self.buffer_text = ""

  def write(self, text: str) -> int:
    self.buffer_text += text
    while "\n" in self.buffer_text:
      line, self.buffer_text = self.buffer_text.split("\n", 1)
      self.writer.line(line)
    return len(text)

  def flush(self) -> None:
    if self.buffer_text:
      self.writer.line(self.buffer_text)
      self.buffer_text = ""


class CommandReader:
  def __init__(self, params: Params) -> None:
    self.params = params

  def poll(self) -> dict[str, Any] | None:
    raw = self.params.get(COMMAND_PARAM)
    if not raw:
      return None
    self.params.remove(COMMAND_PARAM)
    try:
      command = json.loads(raw)
    except (TypeError, ValueError):
      return None
    return command if isinstance(command, dict) and "cmd" in command else None

  def wait(self, accepted: set[str], timeout: float, abort_event: threading.Event | None = None) -> dict[str, Any] | None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
      command = self.poll()
      if command is not None and (command["cmd"] in accepted or command["cmd"] == "abort"):
        return command
      if abort_event is not None and abort_event.is_set():
        return {"cmd": "abort"}
      time.sleep(0.1)
    return None


def open_panda(timeout: float):
  from panda import Panda
  deadline = time.monotonic() + timeout
  last_error: Exception | None = None
  while time.monotonic() < deadline:
    try:
      return Panda()
    except Exception as error:  # pandad may still be releasing the USB device
      last_error = error
      time.sleep(0.5)
  raise RuntimeError(f"could not open the Panda after {timeout:.0f}s: {last_error}")


def run(params: Params, writer: StatusWriter, commands: CommandReader) -> None:
  # The UI clears any stale command before it sets the request, so an early Cancel is kept here.
  panda = open_panda(PANDA_OPEN_TIMEOUT_S)
  from panda import Panda
  panda.set_power_save(False)
  panda.set_safety_mode(Panda.SAFETY_ALLOUTPUT)
  defaults = calibration_args(0, DEFAULT_DLY_OFFSET, DEFAULT_VALIDATION_TORQUE)
  session = cal.CalibrationSession(panda, defaults.bus, defaults.torque_bus, defaults.rate_hz,
                                   defaults.max_driver_torque, defaults.transition_step_time,
                                   defaults.torque_ramp_step)
  stop_watch = threading.Event()

  def watch_abort() -> None:
    while not stop_watch.is_set():
      command = commands.poll()
      if command is not None and command["cmd"] == "abort":
        session.request_abort()
      stop_watch.wait(0.2)

  watcher = threading.Thread(target=watch_abort, name="hrr-cal-ui-abort", daemon=True)
  original: cal.ConfigStatus | None = None
  session_started = False
  keep_final = False
  try:
    panda.set_force_intercept_relay(True)
    panda.set_safety_forwarding_disabled(True)
    session.start()
    session_started = True

    writer.update(state="waiting_hrr", message="Waiting for HRR status", hint="")
    waiting_deadline = time.monotonic() + HRR_STATUS_TIMEOUT_S
    watcher.start()

    def on_waiting(message: str, hint: str) -> bool:
      if time.monotonic() > waiting_deadline:
        raise RuntimeError(f"no HRR status within {HRR_STATUS_TIMEOUT_S / 60:.0f} minutes ({message})")
      writer.update(state="waiting_hrr", message=message, hint=hint)
      return True

    original = session.wait_initial_status(on_waiting)
    session.check_eps_ready()
    session.on_eps_warning = writer.warning
    # The abort watcher consumes every command, so stop it before the UI can offer Start.
    stop_watch.set()
    watcher.join(timeout=1.0)
    writer.update(state="ready", message="HRR connected", hint="",
                  current={"dly": original.dly, "zero": original.zero_offset, "dirty": original.dirty,
                           "angle_offset": original.angle_offset},
                  limits={"max_dly": hrr.MAX_DLY_SAMPLES, "max_dly_offset": MAX_UI_DLY_OFFSET,
                          "max_zero": hrr.SVEC_ZERO_OFFSET_MAX_TENTHS_DEG,
                          "max_validation_torque": MAX_UI_VALIDATION_TORQUE},
                  defaults={"dly_offset": DEFAULT_DLY_OFFSET, "validation_torque": DEFAULT_VALIDATION_TORQUE})

    command = commands.wait({"start", "manual"}, DECISION_TIMEOUT_S)
    if command is None or command["cmd"] not in ("start", "manual"):
      raise cal.CalibrationAborted("calibration cancelled before start" if command else "no start within 10 minutes")
    if command["cmd"] == "manual":
      dly, zero = parse_manual(command)
      writer.update(state="saving", message="Saving to HRR flash")
      print(f"Manual entry: DLY {original.dly} -> {dly}, zero {original.zero_offset:+d} -> {zero:+d}")
      session.apply_pair(dly, zero)
      saved = session.save_current()
      keep_final = True
      print(f"Saved: DLY={saved.dly}, zero={saved.zero_offset:+d}, dirty={saved.dirty}")
      writer.update(state="done", saved=True,
                    message=f"Saved DLY {saved.dly}, zero {saved.zero_offset:+d} ({saved.zero_offset / 10:+.1f}°)")
      return
    dly_start, dly_offset, torque, allow_dirty = parse_start(command, original.dly)
    if original.dirty and not allow_dirty:
      raise RuntimeError("HRR reports unsaved active settings; save or power-cycle the HRR first")

    args = calibration_args(dly_start, dly_offset, torque)
    writer.update(state="running", message="Calibrating", progress=0.0,
                  options={"dly_start": dly_start, "dly_offset": dly_offset, "validation_torque": torque})
    stop_watch.clear()
    watcher = threading.Thread(target=watch_abort, name="hrr-cal-ui-abort", daemon=True)
    watcher.start()
    print(f"Guided calibration: DLY centre {dly_start} +/-{dly_offset}, validation torque {torque} Ncm; "
          + f"original DLY={original.dly} zero={original.zero_offset:+d}")
    winner, _ = cal.run_calibration(session, original, dly_start, dly_offset, args, observer=writer)
    stop_watch.set()
    watcher.join(timeout=1.0)

    writer.update(state="result", message="Calibration finished", progress=1.0)
    command = commands.wait({"save", "discard"}, DECISION_TIMEOUT_S)
    if command is not None and command["cmd"] == "save":
      writer.update(state="saving", message="Saving to HRR flash")
      session.apply_pair(winner.zero.dly, winner.zero.zero_offset)
      saved = session.save_current()
      keep_final = True
      print(f"Saved: DLY={saved.dly}, zero={saved.zero_offset:+d}, dirty={saved.dirty}")
      writer.update(state="done", saved=True,
                    message=f"Saved DLY {saved.dly}, zero {saved.zero_offset:+d} ({saved.zero_offset / 10:+.1f}°)")
    else:
      reason = "Not saved" if command is not None else "No decision within 10 minutes; not saved"
      writer.update(state="done", saved=False, message=f"{reason}. Original settings restored.")
  finally:
    stop_watch.set()
    if original is not None and not keep_final:
      try:
        session.abort_event.clear()
        session.safety_event.clear()
        session.apply_pair(original.dly, original.zero_offset)
        print(f"Restored active DLY={original.dly}, zero={original.zero_offset:+d}; flash was not changed.")
      except RuntimeError as error:
        print(f"WARNING: could not restore original active settings: {error}")
        writer.update(restore_failed=True)
    if session_started:
      session.shutdown()
    panda.set_safety_mode(Panda.SAFETY_SILENT)
    panda.set_force_intercept_relay(False)
    panda.set_safety_forwarding_disabled(False)
    panda.close()


def main() -> None:
  params = Params()
  if not params.get(REQUEST_PARAM):
    return
  log_path = log_dir() / time.strftime("torque_%Y-%m-%d_%H-%M-%S.log")
  writer = StatusWriter(params, log_path)
  stream = _LineStream(writer)
  try:
    with contextlib.redirect_stdout(stream):
      run(params, writer, CommandReader(params))
  except cal.EpsHardFault as error:
    stream.flush()
    writer.update(state="error", eps_hard_fault=True, message=str(error)[:1].upper() + str(error)[1:],
                  hint="Relays were released and the original HRR settings restored. HRR flash was not changed.")
  except cal.CalibrationAborted as error:
    stream.flush()
    text = str(error)
    writer.update(state="aborted", message=text[:1].upper() + text[1:], hint="HRR flash was not changed.")
  except Exception as error:
    stream.flush()
    cloudlog.exception("hrr_torque_calibd failed")
    writer.line(traceback.format_exc())
    writer.update(state="error", message=str(error) or type(error).__name__,
                  hint="Original settings were restored if the HRR was reached.")
  finally:
    stream.flush()
    writer.close()
    # Removing the request makes manager stop this process and start pandad again.
    params.remove(COMMAND_PARAM)
    params.remove(REQUEST_PARAM)


if __name__ == "__main__":
  main()
