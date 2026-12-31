#!/usr/bin/env python3
"""Places where the camera slowed for a curve that was not there. LOG ONLY: nothing here changes the car's speed.

Every time the camera asks for less speed than the car has, the road driven next shows whether it was right. A place
where it was wrong on enough earlier drives and never right, on a road known to be straight, is one where its curve
could be ignored. "would_ignore" logs when that would have happened.
"""
import os
import threading

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

from openpilot.frogpilot.common.frogpilot_variables import CAMERA_CURVES_PATH, CRUISING_SPEED
from openpilot.frogpilot.controls.lib.curve_speed_controller import MAX_TARGET, curve_speed_limits
from openpilot.frogpilot.controls.lib.map_curves import MEMORY_PASSES, METERS_PER_DEGREE

# One slowdown
SLOWDOWN_GAP = 2.          # s, a shorter pause does not end it
CHECK_MARGIN = 40.         # m, road checked beyond the point the camera slowed for
CURVATURE_LENGTH = 10.     # m, smoothing of the curvature driven

# Judging it by the lateral acceleration the road gives at the speed the car had
WRONG_BELOW = 1.0          # m/s^2, otherwise the camera was right
STRAIGHT_BELOW = 0.8       # m/s^2, on earlier passes

# Would it be ignored
WRONG_DRIVES = 2
SAME_PLACE = 50.           # m
SAME_HEADING = 45.         # deg
IGNORE_LENGTH = 100.       # m, a slowdown that goes on for longer is looked up again
PATH_SPACING = 10.         # m

RECORD = np.dtype([("drive", "<i4"), ("latitude", "<f8"), ("longitude", "<f8"), ("bearing", "<f4"), ("lateral_acceleration", "<f4")])


class Slowdown:
  def __init__(self, gps_position, travelled):
    self.gps_position = gps_position

    self.check_until = travelled
    self.max_curvature = 0.
    self.max_speed = 0.
    self.pause = 0.


class CameraCurves:
  def __init__(self, curve_memory):
    self.curve_memory = curve_memory
    self.path = CAMERA_CURVES_PATH

    self.failed = False

    self.current = None
    self.finished = []

    self.curvature = 0.
    self.ignore_place = False
    self.looked_up_at = 0.
    self.travelled = 0.

    self.load()
    self.clear()

  def clear(self):
    self.distance = 0.
    self.right_drives = 0
    self.speed = MAX_TARGET
    self.would_ignore = False
    self.wrong_drives = 0

  def load(self):
    self.records = np.zeros(0, RECORD)
    try:
      if self.path.is_file():
        # Losing power during a write can leave half a record, which would shift everything after it.
        size = self.path.stat().st_size
        if size % RECORD.itemsize:
          os.truncate(self.path, size - size % RECORD.itemsize)
        self.records = np.fromfile(self.path, RECORD)
    except OSError:
      cloudlog.exception("could not read the camera curves")

    # Only earlier drives count, so what is added during this one is not read back.
    self.drive = int(self.records["drive"].max()) + 1 if len(self.records) else 0

  def update(self, gps_position, v_ego, lateral_acceleration, decel, sm, frogpilot_toggles):
    if self.failed or not frogpilot_toggles.curve_speed_controller:
      self.clear()
      self.current = None
      self.finished = []
      return

    try:
      self.update_road(v_ego, sm)
      self.update_slowdown(gps_position, v_ego, lateral_acceleration, decel, sm)
      self.judge()
    except Exception:
      # Only a log, so an error here must not stop the process that plans the car's speed.
      cloudlog.exception("camera curves failed and are off until the next drive")
      self.failed = True
      self.clear()

  def update_road(self, v_ego, sm):
    step = v_ego * DT_MDL
    self.travelled += step

    yaw_rate = sm["liveLocationKalman"].angularVelocityCalibrated.value
    if len(yaw_rate) != 3 or not np.isfinite(yaw_rate[2]):
      # The road can not be judged without it.
      self.current = None
      self.finished = []
      return

    self.curvature += (yaw_rate[2] / max(v_ego, CRUISING_SPEED) - self.curvature) * min(step / CURVATURE_LENGTH, 1.)
    for slowdown in self.finished + [self.current]:
      if slowdown is not None:
        slowdown.max_curvature = max(slowdown.max_curvature, abs(self.curvature))

  def update_slowdown(self, gps_position, v_ego, lateral_acceleration, decel, sm):
    self.distance = 0.
    self.speed = MAX_TARGET

    slowing = False
    if v_ego > CRUISING_SPEED and not (sm["carState"].leftBlinker or sm["carState"].rightBlinker):
      model = sm["modelV2"]
      limits = curve_speed_limits(model.orientationRate.z, model.velocity.x, model.position.x, v_ego, lateral_acceleration, decel)
      if len(limits):
        i = int(np.argmin(limits))
        self.speed = min(float(limits[i]), MAX_TARGET)
        slowing = self.speed < v_ego
        if slowing:
          self.distance = max(float(model.position.x[i]), 0.)

    if slowing:
      if self.current is None and gps_position is not None:
        self.current = Slowdown(gps_position, self.travelled)
        self.look_up(gps_position, v_ego)
      elif self.current is not None and self.travelled - self.looked_up_at > IGNORE_LENGTH:
        self.look_up(gps_position, v_ego)

      if self.current is not None:
        self.current.check_until = max(self.current.check_until, self.travelled + self.distance + CHECK_MARGIN)
        self.current.max_speed = max(self.current.max_speed, v_ego)
        self.current.pause = 0.
    elif self.current is not None:
      self.current.pause += DT_MDL
      if self.current.pause > SLOWDOWN_GAP:
        self.finished.append(self.current)
        self.current = None

    if self.current is None:
      self.right_drives = 0
      self.wrong_drives = 0
      self.ignore_place = False
    self.would_ignore = slowing and self.current is not None and self.ignore_place

  def look_up(self, gps_position, v_ego):
    self.looked_up_at = self.travelled
    self.right_drives = 0
    self.wrong_drives = 0
    self.ignore_place = False
    if gps_position is None or not len(self.records):
      return

    north = (self.records["latitude"] - gps_position["latitude"]) * METERS_PER_DEGREE
    east = (self.records["longitude"] - gps_position["longitude"]) * METERS_PER_DEGREE * np.cos(np.radians(gps_position["latitude"]))
    turn = (self.records["bearing"] - gps_position["bearing"] + 180) % 360 - 180

    here = self.records[(np.hypot(north, east) < SAME_PLACE) & (np.abs(turn) < SAME_HEADING)]
    wrong = here["lateral_acceleration"] < WRONG_BELOW
    self.wrong_drives = len(np.unique(here["drive"][wrong]))
    self.right_drives = len(np.unique(here["drive"][~wrong]))

    if self.wrong_drives >= WRONG_DRIVES and not self.right_drives:
      self.ignore_place = self.known_straight(gps_position, v_ego)

  def known_straight(self, gps_position, v_ego):
    """Whether the road straight ahead was driven often enough and was straight."""
    ahead = np.arange(0., self.distance + CHECK_MARGIN, PATH_SPACING)
    bearing = np.radians(gps_position["bearing"])

    latitude = gps_position["latitude"] + ahead * np.cos(bearing) / METERS_PER_DEGREE
    longitude = gps_position["longitude"] + ahead * np.sin(bearing) / (METERS_PER_DEGREE * np.cos(np.radians(gps_position["latitude"])))
    curvature, passes = self.curve_memory.lookup(latitude, longitude, np.full(len(ahead), gps_position["bearing"]))
    return bool(np.all(passes >= MEMORY_PASSES) and v_ego**2 * np.max(curvature) < STRAIGHT_BELOW)

  def judge(self):
    done = [slowdown for slowdown in self.finished if self.travelled >= slowdown.check_until]
    if not done:
      return
    self.finished = [slowdown for slowdown in self.finished if self.travelled < slowdown.check_until]

    rows = np.array([(self.drive, slowdown.gps_position["latitude"], slowdown.gps_position["longitude"], slowdown.gps_position["bearing"],
                      slowdown.max_speed**2 * slowdown.max_curvature) for slowdown in done], RECORD)
    threading.Thread(target=self.append, args=(rows,), daemon=True).start()

  def append(self, rows):
    try:
      with open(self.path, "ab") as file:
        file.write(rows.tobytes())
    except OSError:
      cloudlog.exception("could not add to the camera curves")
