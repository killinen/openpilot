import datetime
from pathlib import Path

_MIN_DATE = datetime.datetime(year=2024, month=3, day=30)

def min_date():
  # on systemd systems, the default time is the systemd build time
  systemd_path = Path("/lib/systemd/systemd")
  if systemd_path.exists():
    d = datetime.datetime.fromtimestamp(systemd_path.stat().st_mtime)
    return d + datetime.timedelta(days=1)
  return _MIN_DATE

def system_time_valid():
  return datetime.datetime.now() > min_date()


def build_timestamp(commit_date: str | None) -> int | None:
  # GitCommitDate is the quoted output of git show --format='%ct %ci'.
  parts = (commit_date or "").strip("' ").split()
  if parts and len(parts[0]) == 10 and parts[0].isascii() and parts[0].isdigit():
    return int(parts[0])
  return None
