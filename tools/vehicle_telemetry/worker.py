"""Offroad telemetry dispatch, durable retries, and transport for optional collectors."""

from __future__ import annotations

from collections.abc import Callable
from datetime import UTC, datetime
import os
import time
from typing import Any

from openpilot.tools.vehicle_telemetry.telemetry_queue import database_path, open_queue
from openpilot.tools.vehicle_telemetry.collectors import Collector, enabled_collectors
from openpilot.tools.teletyped.helper import API_URL, PERSIST_ROOT, build_auth_headers, capture_exception, http_post, log
from openpilot.tools.vehicle_telemetry.route_logs import DriveLogSet, _segment_number, discover_drive_logs


TELEMETRY_UPLOAD_PATH = f"{API_URL}/drive-telemetry"


def _env_int(name: str, default: int, minimum: int) -> int:
  try:
    return max(minimum, int(os.environ.get(name, str(default))))
  except ValueError:
    return default


TELEMETRY_MAX_PER_TICK = _env_int("TELETYPED_TELEMETRY_MAX_PER_TICK", 1, 1)
TELEMETRY_RETRY_INTERVAL = _env_int("TELETYPED_TELEMETRY_RETRY_INTERVAL", 900, 0)
TELEMETRY_SETTLE_SECONDS = 120
TELEMETRY_BATCH_SIZE = 600
_TELEMETRY_STATE_PATH: str | None = None


class AnalysisInterrupted(Exception):
  pass


def _is_onroad() -> bool:
  from openpilot.common.params import Params

  return bool(Params().get_bool("IsOnroad"))


def analyze_telemetry(
  drive: DriveLogSet,
  device_id: str,
  collectors: list[Collector],
  log_reader: Any | None = None,
  should_stop: Callable[[], bool] = _is_onroad,
) -> list[dict[str, Any]]:
  if log_reader is None:
    from openpilot.tools.lib.logreader import LogReader

    log_reader = LogReader

  if not drive.paths or should_stop():
    raise AnalysisInterrupted

  def read_messages(path: str) -> list[Any]:
    if should_stop():
      raise AnalysisInterrupted
    return list(log_reader(path, sort_by_time=True))

  # CAN can precede carParams by several seconds. Resolve logged identity before
  # replaying samples, retaining only one segment at a time in memory.
  first_messages = read_messages(drive.paths[0])
  vehicle: tuple[str, str] | None = None
  for index, path in enumerate(drive.paths):
    messages = first_messages if index == 0 else read_messages(path)
    cp_message = next((msg for msg in messages if msg.which() == "carParams"), None)
    if cp_message is not None:
      vehicle = (str(cp_message.carParams.carName), str(cp_message.carParams.carFingerprint))
      break
  if vehicle is None:
    return []
  active = [collector for collector in collectors if collector.matches(*vehicle)]
  if not active:
    return []
  start_ns: int | None = None
  recorded_at: str | None = None
  metadata: dict[str, Any] = {}
  for path_index, path in enumerate(drive.paths):
    if should_stop():
      raise AnalysisInterrupted
    messages = first_messages if path_index == 0 else read_messages(path)
    segment = _segment_number(path)
    for index, msg in enumerate(messages):
      if index % 1000 == 0 and should_stop():
        raise AnalysisInterrupted
      now_ns = int(msg.logMonoTime)
      if start_ns is None:
        start_ns = now_ns
      which = msg.which()
      if which == "carParams":
        logged_vehicle = (str(msg.carParams.carName), str(msg.carParams.carFingerprint))
        if vehicle != logged_vehicle:
          raise ValueError("Vehicle metadata changed within the route")
      elif which == "initData":
        init = msg.initData
        wall_ns = int(getattr(init, "wallTimeNanos", 0))
        if wall_ns > 0 and recorded_at is None:
          recorded_at = datetime.fromtimestamp((wall_ns + start_ns - now_ns) / 1e9, UTC).isoformat()
        metadata = {
          "version": str(getattr(init, "version", "")) or None,
          "git_commit": str(getattr(init, "gitCommit", "")) or None,
          "git_branch": str(getattr(init, "gitBranch", "")) or None,
        }
      for collector in active:
        collector.observe(msg, (now_ns - start_ns) / 1e9, segment)
    if path_index == 0:
      first_messages = []

  payloads = []
  for collector in active:
    result = collector.result()
    if result is None:
      continue
    samples = result.pop("samples")
    first_batch = result.pop("first_batch", {})
    batch_count = max(1, (len(samples) + TELEMETRY_BATCH_SIZE - 1) // TELEMETRY_BATCH_SIZE)
    for batch_index in range(batch_count):
      payloads.append(
        {
          "schema_version": collector.schema_version,
          "collector": collector.key,
          "device_id": device_id,
          "drive": drive.name,
          "source_fingerprint": drive.fingerprint,
          "car_name": vehicle[0] if vehicle else "",
          "car_fingerprint": vehicle[1] if vehicle else "",
          "recorded_at": recorded_at,
          "start_mono_time_ns": start_ns,
          "segment_count": len(drive.paths),
          "segments": [_segment_number(path) for path in drive.paths],
          "batch_index": batch_index,
          "batch_count": batch_count,
          "generated_at": datetime.now(UTC).isoformat(),
          **metadata,
          "data": {
            **result,
            **(first_batch if batch_index == 0 else {}),
            "samples": samples[batch_index * TELEMETRY_BATCH_SIZE : (batch_index + 1) * TELEMETRY_BATCH_SIZE],
          },
        }
      )
  return payloads


def _state_path() -> str:
  global _TELEMETRY_STATE_PATH
  if _TELEMETRY_STATE_PATH is None:
    directories = (os.path.join(PERSIST_ROOT, "comma"), os.path.join(PERSIST_ROOT, "teletyped"), "/tmp/comma")
    for directory in directories:
      path = os.path.join(directory, "teletyped_telemetry_state.json.gz")
      if os.path.isfile(database_path(path)) or os.path.isfile(path) or os.path.isfile(path[:-3]):
        _TELEMETRY_STATE_PATH = path
        return path
    for directory in directories:
      try:
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, "teletyped_telemetry_state.json.gz")
        with open(path + ".write-test", "w", encoding="utf-8"):
          pass
        os.remove(path + ".write-test")
        _TELEMETRY_STATE_PATH = path
        break
      except OSError:
        continue
    if _TELEMETRY_STATE_PATH is None:
      raise OSError("No writable telemetry state directory")
  return _TELEMETRY_STATE_PATH


def _job_key(drive_name: str, collector: Collector) -> str:
  return f"{collector.key}:{collector.schema_version}:{drive_name}"


def _needs_analysis(job: dict[str, Any], fingerprint: str) -> bool:
  if job.get("status") == "pending_upload":
    return False
  if job.get("fingerprint") != fingerprint:
    return True
  if job.get("status") in {"uploaded", "no_data", "validation_failed"}:
    return False
  elapsed = time.time() - job.get("last_attempt_at", 0)
  return not 0 <= elapsed < TELEMETRY_RETRY_INTERVAL


def _upload_pending(queue, key, job, headers):
  try:
    if _is_onroad():
      return
    job["last_attempt_at"] = time.time()
    with queue.db:
      queue.save_job(key, job)
    while job["next_batch"] < job["batch_count"]:
      if _is_onroad():
        return
      # A backlog may outlast the device JWT; the helper renews it lazily.
      batch_headers = {**headers, **build_auth_headers()} if "X-Device-JWT" in headers else headers
      response = http_post(
        TELEMETRY_UPLOAD_PATH, data=queue.batch(key, job),
        headers={**batch_headers, "Content-Type": "application/json", "Content-Encoding": "gzip"}, timeout=30,
      )
      if response.status_code not in (409, 422):
        response.raise_for_status()
      rejected = response.status_code == 422
      if rejected:
        log(f"Telemetry validation failed for {key} batch {job['next_batch']}", "WARN")
      queue.advance(key, job, rejected)
    job["status"] = "validation_failed" if job.get("rejected_count") else "uploaded"
    job.pop("last_error", None)
    with queue.db:
      queue.save_job(key, job)
    if job["status"] == "uploaded":
      log(f"Uploaded vehicle telemetry: {key}")
  except Exception as error:
    job["last_error"] = str(error)[:300]
    with queue.db:
      queue.save_job(key, job)
    capture_exception(error)
    log(f"Vehicle telemetry upload failed for {key}: {error}", "WARN")


def telemetry_step(device_id: str, headers: dict[str, str]) -> None:
  collectors = enabled_collectors()
  if not collectors or _is_onroad():
    return
  try:
    with open_queue(_state_path()) as queue:
      _process_queue(queue, collectors, device_id, headers)
  except BlockingIOError:
    return  # Another worker owns this queue.


def _process_queue(queue, collectors, device_id, headers):
  jobs = queue.jobs()
  processed = 0
  enabled_keys = {collector.key for collector in collectors}
  # Retry durable payloads even if loggerd has since deleted their source files.
  for key, job in list(jobs.items()):
    if key.split(":", 1)[0] not in enabled_keys or job.get("status") != "pending_upload":
      continue
    elapsed = time.time() - job.get("last_attempt_at", 0)
    if 0 <= elapsed < TELEMETRY_RETRY_INTERVAL:
      continue
    _upload_pending(queue, key, jobs[key], headers)
    processed += 1
    if processed >= TELEMETRY_MAX_PER_TICK or _is_onroad():
      return

  for drive in discover_drive_logs(rlogs_only=True):
    if _is_onroad():
      return
    missing = [
      collector
      for collector in collectors
      if _needs_analysis(
        jobs.get(_job_key(drive.name, collector), {}),
        drive.fingerprint,
      )
    ]
    if not missing:
      continue
    try:
      if any(time.time() - os.stat(path).st_mtime < TELEMETRY_SETTLE_SECONDS for path in drive.paths):
        continue
      # Collectors hold cross-segment freshness/counters for this route only.
      fresh = [type(collector)() for collector in missing]
      payloads = analyze_telemetry(drive, device_id, fresh)
      # Do not queue a snapshot that changed while being read.
      current = next((item for item in discover_drive_logs(rlogs_only=True) if item.name == drive.name), None)
      if current is None or current.fingerprint != drive.fingerprint:
        continue
    except AnalysisInterrupted:
      return
    except Exception as error:
      capture_exception(error)
      # Retry analysis later rather than permanently losing a transient read failure.
      for collector in missing:
        key = _job_key(drive.name, collector)
        jobs[key] = {
          "fingerprint": drive.fingerprint,
          "status": "analysis_error",
          "last_attempt_at": time.time(),
          "last_error": str(error)[:300],
        }
        with queue.db:
          queue.save_job(key, jobs[key])
      log(f"Vehicle telemetry analysis failed for {drive.name}: {error}", "WARN")
    else:
      with queue.db:
        for collector in missing:
          key = _job_key(drive.name, collector)
          batches = [payload for payload in payloads if payload["collector"] == collector.key]
          jobs[key] = queue.replace_job(key, {
            "fingerprint": drive.fingerprint,
            "status": "pending_upload" if batches else "no_data",
            **({"payloads": batches, "next_batch": 0} if batches else {}),
          })
      for collector in missing:
        key = _job_key(drive.name, collector)
        if jobs[key]["status"] == "pending_upload":
          _upload_pending(queue, key, jobs[key], headers)
    processed += 1
    if processed >= TELEMETRY_MAX_PER_TICK:
      return
