#!/usr/bin/env python3
"""Places where the model heads for the wrong lane, such as a turn lane that opens straight ahead. LOG ONLY: nothing here steers.

The driving model takes "keep left" and "keep right" as an input. At a place where the driver often had to steer against
the model, always to the same side, one such hint shortly before could keep the car in its lane. "would_give" logs when
the hint would be on. In simulation one hint at half strength about 70 m before worked, repeated hints steered far too much.
"""
import os
import threading

from collections import deque

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

from openpilot.frogpilot.common.frogpilot_variables import LANE_HINTS_PATH
from openpilot.frogpilot.controls.lib.map_curves import METERS_PER_DEGREE

MIN_SPEED = 7.             # m/s

# One correction by the driver
BLINKER_TIME = 2.          # s before and after, turning off or changing lane says nothing about the model
CORRECTION_TIME = (0.5, 10.)   # s, shorter is a bump, longer is the driver steering
MIN_DIFFERENCE = 0.3       # m/s^2, between what the model wanted and what the car did
MAX_LATERAL_ACCEL = 1.5    # m/s^2, more is a real curve, where the car cuts or misses it for other reasons

# Places
HINT_DISTANCE = 70.        # m before the correction
MIN_DRIVES = 2
MIN_SHARE = 0.25           # of the drives past a known place, else it was chance
SAME_PLACE = 40.           # m
SAME_HEADING = 45.         # deg

# Giving the hint
LATE = 15.                 # m past the point where it belongs it is too late
OFF_ROAD = 15.             # m sideways, further is another road
PAST = 30.                 # m beyond the place the hint ends

# One correction, or with side 0 a pass of a known place that needed none.
RECORD = np.dtype([("drive", "<i4"), ("side", "<i4"), ("latitude", "<f8"), ("longitude", "<f8"), ("bearing", "<f4"), ("difference", "<f4")])


def offset(latitude, longitude, gps_position):
  """Metres north and east of the car."""
  north = (latitude - gps_position["latitude"]) * METERS_PER_DEGREE
  east = (longitude - gps_position["longitude"]) * METERS_PER_DEGREE * np.cos(np.radians(gps_position["latitude"]))
  return north, east


def turn(bearing, other):
  return np.abs((bearing - other + 180) % 360 - 180)


def find_places(records):
  """Where the driver corrected on enough drives, always to the same side."""
  places = []
  left = records
  while len(left):
    first = left[0]
    north, east = offset(left["latitude"], left["longitude"], first)
    here = (np.hypot(north, east) < SAME_PLACE) & (turn(left["bearing"], first["bearing"]) < SAME_HEADING)
    group, left = left[here], left[~here]

    corrections = group[group["side"] != 0]
    drives = len(np.unique(corrections["drive"]))
    if drives >= MIN_DRIVES and drives >= MIN_SHARE * len(np.unique(group["drive"])) and len(np.unique(corrections["side"])) == 1:
      bearing = first["bearing"] + np.median((corrections["bearing"] - first["bearing"] + 180) % 360 - 180)
      places.append((drives, corrections["side"][0], np.median(corrections["latitude"]), np.median(corrections["longitude"]), bearing, 0.))
  return np.array(places, RECORD)


class LaneHints:
  def __init__(self):
    self.path = LANE_HINTS_PATH

    self.failed = False

    self.correction = None

    self.blinker_time = BLINKER_TIME
    self.travelled = 0.

    self.passed = {}
    self.trail = deque()

    self.load()
    self.clear()

  def clear(self):
    self.distance = 0.
    self.drives = 0
    self.side = 0
    self.would_give = False

    self.hint_end = None
    self.place = None

  def load(self):
    records = np.zeros(0, RECORD)
    try:
      if self.path.is_file():
        # Losing power during a write can leave half a record, which would shift everything after it.
        size = self.path.stat().st_size
        if size % RECORD.itemsize:
          os.truncate(self.path, size - size % RECORD.itemsize)
        records = np.fromfile(self.path, RECORD)
    except OSError:
      cloudlog.exception("could not read the lane hints")

    # Only earlier drives count, so what is added during this one is not read back.
    self.drive = int(records["drive"].max()) + 1 if len(records) else 0
    self.places = find_places(records)

  def update(self, gps_position, v_ego, sm):
    if self.failed:
      return

    try:
      self.travelled += v_ego * DT_MDL
      self.blinker_time = 0. if sm["carState"].leftBlinker or sm["carState"].rightBlinker else self.blinker_time + DT_MDL

      self.update_trail(gps_position)
      self.update_correction(v_ego, sm)
      self.update_hint(gps_position, v_ego, sm)
    except Exception:
      # Only a log, so an error here must not stop the process that plans the car's speed.
      cloudlog.exception("lane hints failed and are off until the next drive")
      self.failed = True
      self.clear()

  def update_trail(self, gps_position):
    if gps_position is not None and (not self.trail or self.travelled - self.trail[-1][0] >= 1.):
      self.trail.append((self.travelled, gps_position))
    while len(self.trail) > 1 and self.travelled - self.trail[1][0] >= HINT_DISTANCE:
      self.trail.popleft()

  def update_correction(self, v_ego, sm):
    if self.blinker_time < BLINKER_TIME:
      self.correction = None
      return

    if sm["carState"].steeringPressed and sm["carControl"].latActive and v_ego > MIN_SPEED:
      if self.correction is None and self.trail and abs(self.travelled - self.trail[0][0] - HINT_DISTANCE) < 10.:
        self.correction = {"hint": self.trail[0][1], "time": 0., "pause": 0., "difference": 0., "lateral_accel": 0.}

      if self.correction is not None:
        driven = sm["controlsState"].curvature * v_ego**2
        difference = driven - sm["controlsState"].desiredCurvature * v_ego**2
        if abs(difference) > abs(self.correction["difference"]):
          self.correction["difference"] = difference
        self.correction["lateral_accel"] = max(self.correction["lateral_accel"], abs(driven))
        self.correction["time"] += self.correction["pause"] + DT_MDL
        self.correction["pause"] = 0.

    elif self.correction is not None:
      # Saved once no blinker followed: that would mean the driver was going somewhere else.
      self.correction["pause"] += DT_MDL
      if self.correction["pause"] >= BLINKER_TIME:
        self.save(self.correction)
        self.correction = None

  def save(self, correction):
    if not CORRECTION_TIME[0] <= correction["time"] <= CORRECTION_TIME[1]:
      return
    if abs(correction["difference"]) < MIN_DIFFERENCE or correction["lateral_accel"] > MAX_LATERAL_ACCEL:
      return

    self.record(np.sign(correction["difference"]), correction["hint"], correction["difference"])

  def record(self, side, position, difference):
    row = np.array([(self.drive, side, position["latitude"], position["longitude"], position["bearing"], difference)], RECORD)
    threading.Thread(target=self.append, args=(row,), daemon=True).start()

  def append(self, rows):
    try:
      with open(self.path, "ab") as file:
        file.write(rows.tobytes())
    except OSError:
      cloudlog.exception("could not add to the lane hints")

  def update_hint(self, gps_position, v_ego, sm):
    if self.hint_end is None and gps_position is not None and len(self.places):
      north, east = offset(self.places["latitude"], self.places["longitude"], gps_position)
      bearing = np.radians(self.places["bearing"])
      past = -(north * np.cos(bearing) + east * np.sin(bearing))
      sideways = east * np.cos(bearing) - north * np.sin(bearing)

      here = (past >= 0) & (past <= LATE) & (np.abs(sideways) < OFF_ROAD) & (turn(self.places["bearing"], gps_position["bearing"]) < SAME_HEADING)
      for i in np.flatnonzero(here):
        # Once per pass, GPS noise could cross the line again.
        if self.travelled - self.passed.get(int(i), -np.inf) > 2 * (HINT_DISTANCE + PAST):
          self.passed[int(i)] = self.travelled
          self.start_hint(self.places[i], float(past[i]), v_ego, sm)
          break

    if self.hint_end is not None:
      self.distance = self.hint_end - PAST - self.travelled
      if self.travelled >= self.hint_end:
        if self.would_give:
          # Passed without a correction. Once hints are really given this no longer shows that none was needed.
          self.record(0, self.place, 0.)
        self.clear()
      elif self.blinker_time == 0. or not sm["carControl"].latActive or sm["carState"].steeringPressed:
        # The driver has other plans, or is already steering.
        self.would_give = False

  def start_hint(self, place, past, v_ego, sm):
    self.drives = int(place["drive"])
    self.side = int(place["side"])
    self.place = place
    self.hint_end = self.travelled - past + HINT_DISTANCE + PAST
    self.would_give = v_ego > MIN_SPEED and self.blinker_time >= BLINKER_TIME
