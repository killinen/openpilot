#!/usr/bin/env python3
import os
import subprocess
import time
from typing import NoReturn

from timezonefinder import TimezoneFinder

import cereal.messaging as messaging
from openpilot.common.time import build_timestamp, system_time_valid
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware import AGNOS


def set_timezone(timezone):
  valid_timezones = subprocess.check_output('timedatectl list-timezones', shell=True, encoding='utf8').strip().split('\n')
  if timezone not in valid_timezones:
    cloudlog.error(f"Timezone not supported {timezone}")
    return

  cloudlog.debug(f"Setting timezone to {timezone}")
  try:
    if AGNOS:
      tzpath = os.path.join("/usr/share/zoneinfo/", timezone)
      subprocess.check_call(f'sudo su -c "ln -snf {tzpath} /data/etc/tmptime && \
                              mv /data/etc/tmptime /data/etc/localtime"', shell=True)
      subprocess.check_call(f'sudo su -c "echo \"{timezone}\" > /data/etc/timezone"', shell=True)
    else:
      subprocess.check_call(f'sudo timedatectl set-timezone {timezone}', shell=True)
  except subprocess.CalledProcessError:
    cloudlog.exception(f"Error setting timezone to {timezone}")


class GpsClockRecovery:
  """Bootstrap an invalid AGNOS clock only. Leave normal timekeeping to NTP."""

  def __init__(self, commit_date: str | None):
    self.build_time = build_timestamp(commit_date)
    self.samples: list[tuple[float, float]] = []

  def update(self, gps_ms: int, mono: float, valid: bool) -> None:
    gps = gps_ms / 1000
    if (not AGNOS or not valid or system_time_valid() or self.build_time is None
        or not self.build_time <= gps < self.build_time + 10 * 366 * 86400):
      self.samples.clear()
      return

    # timed normally samples every 10 seconds. Reject frozen timestamps,
    # jumps, and samples spanning a loss of GPS.
    if self.samples:
      last_gps, last_mono = self.samples[-1]
      elapsed = mono - last_mono
      if not 5 <= elapsed <= 15 or abs(gps - last_gps - elapsed) > 1:
        self.samples.clear()
    self.samples.append((gps, mono))
    if len(self.samples) < 3:
      return
    self.samples.clear()
    if system_time_valid() or gps - time.time() < 10:
      return
    try:
      subprocess.run(["sudo", "-n", "/usr/bin/date", "-s", f"@{gps:.3f}"], check=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
      cloudlog.exception("timed.failed_setting_time")


def main() -> NoReturn:
  """
    timed has two responsibilities:
    - getting the current time
    - getting the current timezone

    GPS directly gives time, and timezone is looked up from GPS position.
    AGNOS will also use NTP to update the time.
  """

  params = Params()
  recovery = GpsClockRecovery(params.get("GitCommitDate", encoding="utf8"))

  # Restore timezone from param
  tz = params.get("Timezone", encoding='utf8')
  tf = TimezoneFinder()
  if tz is not None:
    cloudlog.debug("Restoring timezone from param")
    set_timezone(tz)

  pm = messaging.PubMaster(['clocks'])
  sm = messaging.SubMaster(['liveLocationKalman'])
  while True:
    sm.update(1000)

    msg = messaging.new_message('clocks')
    msg.valid = system_time_valid()
    msg.clocks.wallTimeNanos = time.time_ns()
    pm.send('clocks', msg)

    llk = sm['liveLocationKalman']
    mono = sm.logMonoTime['liveLocationKalman'] / 1e9
    fresh = sm.updated['liveLocationKalman'] and llk.gpsOK and 0 <= time.monotonic() - mono <= 0.2
    recovery.update(llk.unixTimestampMillis, mono, fresh and sm.valid['liveLocationKalman'])
    if not fresh:
      continue

    # set timezone
    pos = llk.positionGeodetic.value
    if len(pos) == 3:
      gps_timezone = tf.timezone_at(lat=pos[0], lng=pos[1])
      if gps_timezone is None:
        cloudlog.critical(f"No timezone found based on {pos=}")
      else:
        set_timezone(gps_timezone)
        params.put_nonblocking("Timezone", gps_timezone)

    time.sleep(10)

if __name__ == "__main__":
  main()
