"""Offroad telemetry spool. Immutable gzip batches and their cursor commit together."""

from __future__ import annotations

from contextlib import closing, contextmanager
import fcntl
import gzip
import json
from pathlib import Path
import sqlite3


def database_path(legacy_path: str) -> str:
  return legacy_path.removesuffix(".gz").removesuffix(".json") + ".sqlite3"


class TelemetryQueue:
  def __init__(self, db: sqlite3.Connection):
    self.db = db

  def jobs(self):
    return {key: json.loads(meta) for key, meta in self.db.execute("SELECT id,metadata FROM jobs ORDER BY rowid")}

  def save_job(self, key, job):
    self.db.execute("INSERT INTO jobs(id,metadata) VALUES(?,?) ON CONFLICT(id) DO UPDATE SET metadata=excluded.metadata",
                    (key, json.dumps(job, allow_nan=False, separators=(",", ":"))))

  def replace_job(self, key, job):
    # The caller owns the transaction. Store compressed batches once, including
    # failed batches from an older queue even if the source drive has expired.
    metadata = dict(job)
    batches = metadata.pop("payloads", [])
    rejected = set(metadata.pop("rejected_batches", []))
    saved_rejections = metadata.pop("rejected_payloads", [])
    fingerprint = metadata["fingerprint"] if batches or saved_rejections else metadata.get("fingerprint", "")
    self.db.execute("DELETE FROM batches WHERE job=? AND fingerprint=? AND rejected=0", (key, fingerprint))
    if job["status"] == "pending_upload":
      if not 0 <= job["next_batch"] <= len(batches):
        raise ValueError("Invalid pending telemetry cursor")
      metadata["batch_count"] = len(batches)
    def store(index, payload, is_rejected):
      encoded = gzip.compress(json.dumps(payload, allow_nan=False, separators=(",", ":")).encode(), compresslevel=6, mtime=0)
      self.db.execute("INSERT OR REPLACE INTO batches VALUES(?,?,?,?,?)", (key, fingerprint, index, encoded, is_rejected))
    for index, batch in enumerate(batches):
      if index >= job["next_batch"] or index in rejected:
        store(index, batch, index in rejected)
    for index, batch in enumerate(saved_rejections):
      store(batch.get("batch_index", index), batch, True)
    if rejected or saved_rejections:
      metadata["rejected_count"] = len(rejected) + len(saved_rejections)
    self.save_job(key, metadata)
    return metadata

  def batch(self, key, job):
    row = self.db.execute("SELECT payload FROM batches WHERE job=? AND fingerprint=? AND idx=?",
                          (key, job["fingerprint"], job["next_batch"])).fetchone()
    if row is None:
      raise ValueError("Missing pending telemetry batch")
    return row[0]

  def advance(self, key, job, rejected):
    with self.db:
      args = (key, job["fingerprint"], job["next_batch"])
      updated = dict(job)
      if rejected:
        self.db.execute("UPDATE batches SET rejected=1 WHERE job=? AND fingerprint=? AND idx=?", args)
        updated["rejected_count"] = updated.get("rejected_count", 0) + 1
      else:
        self.db.execute("DELETE FROM batches WHERE job=? AND fingerprint=? AND idx=?", args)
      updated["next_batch"] += 1
      self.save_job(key, updated)
    job.update(updated)


@contextmanager
def open_queue(legacy_path):
  path = database_path(legacy_path)
  # A second sender sharing this queue must not dispatch the same cursor.
  with open(path + ".lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with closing(sqlite3.connect(path)) as db:
      queue = TelemetryQueue(db)
      version = db.execute("PRAGMA user_version").fetchone()[0]
      if version == 0:
        with db:
          db.execute("BEGIN IMMEDIATE")
          db.execute("CREATE TABLE jobs (id TEXT PRIMARY KEY, metadata TEXT NOT NULL)")
          db.execute("""CREATE TABLE batches (job TEXT, fingerprint TEXT, idx INTEGER, payload BLOB NOT NULL,
                     rejected INTEGER NOT NULL, PRIMARY KEY(job,fingerprint,idx)) WITHOUT ROWID""")
          legacy = Path(legacy_path)
          if not legacy.exists() and legacy.suffix == ".gz":
            legacy = legacy.with_suffix("")
          if legacy.exists():
            with legacy.open("rb") as src:
              compressed = src.read(2) == b"\x1f\x8b"
              src.seek(0)
              if compressed:
                with gzip.GzipFile(fileobj=src) as decoded:
                  state = json.load(decoded)
              else:
                state = json.load(src)
            if not isinstance(state, dict) or state.get("version") != 1 or not isinstance(state.get("jobs"), dict):
              raise ValueError("Invalid legacy telemetry queue")
            for key, job in state["jobs"].items():
              queue.replace_job(key, job)
          db.execute("PRAGMA user_version=1")
      elif version != 1:
        raise ValueError("Unsupported telemetry database version")
      yield queue
