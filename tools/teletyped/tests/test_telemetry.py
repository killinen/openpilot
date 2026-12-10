from types import SimpleNamespace

from openpilot.tools.teletyped import collectors, telemetry


def test_empty_collector_registry_does_not_scan_logs(monkeypatch):
  assert collectors.enabled_collectors() == []

  def unexpected_scan(*args, **kwargs):
    raise AssertionError("telemetry scanned logs without a collector")

  monkeypatch.setattr(telemetry, "discover_drive_logs", unexpected_scan)
  telemetry.telemetry_step("device", {"X-Device-JWT": "token"})


def test_rejected_batch_is_retained_and_the_next_batch_uploads(monkeypatch):
  state = {"jobs": {"route": {
    "status": "pending_upload", "fingerprint": "revision", "next_batch": 0,
    "payloads": [{"batch_index": 0}, {"batch_index": 1}],
  }}}
  uploaded = []
  def post(url, *, data, headers, timeout):
    uploaded.append(data)
    return SimpleNamespace(status_code=422 if len(uploaded) == 1 else 201, raise_for_status=lambda: None)
  monkeypatch.setattr(telemetry, "http_post", post)
  monkeypatch.setattr(telemetry, "_save_state", lambda value: None)
  monkeypatch.setattr(telemetry, "_is_onroad", lambda: False)
  telemetry._upload_pending(state, "route", {})
  assert len(uploaded) == 2
  job = state["jobs"]["route"]
  assert job["rejected_payloads"] == [{"batch_index": 0}]
  assert job["status"] == "validation_failed"
  assert not telemetry._needs_analysis(job, "revision")
