import json
import gzip
from types import SimpleNamespace

from openpilot.tools.teletyped import collectors, telemetry


def test_empty_collector_registry_does_not_scan_logs(monkeypatch):
  assert collectors.enabled_collectors() == []

  def unexpected_scan(*args, **kwargs):
    raise AssertionError("telemetry scanned logs without a collector")

  monkeypatch.setattr(telemetry, "discover_drive_logs", unexpected_scan)
  telemetry.telemetry_step("device", {"X-Device-JWT": "token"})


def test_rejected_batch_is_retained_and_the_next_batch_uploads(monkeypatch, tmp_path):
  uploaded = []
  def post(url, *, data, headers, timeout):
    uploaded.append(json.loads(gzip.decompress(data)))
    return SimpleNamespace(status_code=422 if len(uploaded) == 1 else 201, raise_for_status=lambda: None)

  monkeypatch.setattr(telemetry, "http_post", post)
  monkeypatch.setattr(telemetry, "_is_onroad", lambda: False)
  path = str(tmp_path / "queue.json.gz")
  with telemetry.open_queue(path) as queue:
    with queue.db:
      job = queue.replace_job("route", {"status": "pending_upload", "fingerprint": "revision",
                                       "next_batch": 0, "payloads": [{"batch_index": 0}, {"batch_index": 1}]})
    telemetry._upload_pending(queue, "route", job, {})
  with telemetry.open_queue(path) as queue:
    jobs = queue.jobs()
    assert jobs["route"]["status"] == "validation_failed"
    assert jobs["route"]["rejected_count"] == 1
    assert "payloads" not in jobs["route"]
    [(encoded, rejected)] = queue.db.execute("SELECT payload,rejected FROM batches")
    assert rejected == 1 and json.loads(gzip.decompress(encoded)) == uploaded[0]
    assert not telemetry._needs_analysis(jobs["route"], "revision")
  assert len(uploaded) == 2


def test_gzip_migration_preserves_cursor_and_previous_rejections(tmp_path):
  path = tmp_path / "queue.json.gz"
  batches = [{"batch_index": index} for index in range(3)]
  old_job = {"status": "pending_upload", "fingerprint": "revision",
             "payloads": batches, "next_batch": 2, "rejected_batches": [0]}
  path.write_bytes(gzip.compress(json.dumps({"version": 1, "jobs": {"route": old_job}}).encode()))
  with telemetry.open_queue(str(path)) as queue:
    job = queue.jobs()["route"]
    assert json.loads(gzip.decompress(queue.batch("route", job))) == batches[2]
    assert job["rejected_count"] == 1
    assert list(queue.db.execute("SELECT idx,rejected FROM batches ORDER BY idx")) == [(0, 1), (2, 0)]
    queue.advance("route", job, False)
  with telemetry.open_queue(str(path)) as queue:
    assert queue.jobs()["route"]["next_batch"] == 3
    assert list(queue.db.execute("SELECT idx,rejected FROM batches")) == [(0, 1)]
