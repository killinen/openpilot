#!/usr/bin/env python3
"""Curve speed from OpenStreetMap. Always logged; it lowers the car's speed only with the "Map Curves" toggle, see
curve_speed_controller.py.

About once a second mapd writes the road points ahead of the car to the MapCurvatures param. Its own
curvature is averaged over several points and misses many tight curves, so it is computed here from the
points. Small kinks in the drawn road look like curves, so a point counts only as much as the gentler of
two estimates, and where the car has driven before the curvature measured then overrules the map.
"""
import json
import os
import threading

import numpy as np

from openpilot.common.conversions import Conversions as CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog

from openpilot.frogpilot.common.frogpilot_variables import CRUISING_SPEED, CURVE_MEMORY_PATH, params_memory
from openpilot.frogpilot.controls.lib.curve_speed_controller import MAX_TARGET, REACTION_TIME

METERS_PER_DEGREE = 111320.

# Road geometry
ARC_SPACING = 30.          # m, the wider curvature estimate is the circle through points this far behind and ahead
CORNER_ANGLE = 40.         # deg, a sharper turn within CORNER_LENGTH is a junction: nothing after it is trusted
CORNER_LENGTH = 15.        # m
GEOMETRY_LENGTH = 800.     # m, road points further ahead are not used
MAX_LOOKAHEAD = 500.       # m
LOOKAHEAD_RESERVE = 100.   # m, road read beyond that for the distance driven until the next map message
MAX_ROAD_OFFSET = 30.      # m, further from the drawn road than this means the wrong road
MIN_CURVATURE = 1 / 400    # 1/m, gentler curves are left to the camera
ROAD_SPACING = 10.         # m
MAP_TIMEOUT = 3.           # s without a new map message

# Slowing for the curve
# Plan with this share of what the car loses when coasting now: further on it may lose less, mostly because of the slope.
COAST_FRACTION = 0.3
COAST_DECEL_LIMITS = (0.12, 0.8)  # m/s^2
DEFAULT_COAST_ACCEL = -0.15       # m/s^2, until the car's own coasting ability is known
MAX_SET_SPEED = 95 * CV.KPH_TO_MS  # curves this fast are rare, map kinks are not

# Curvature measured on earlier drives
BLINKER_MARGIN = 50.       # m, turning off or changing lane says nothing about the road
CELL_SIZE = 20.            # m
CELL_LONGITUDE_SCALE = METERS_PER_DEGREE * np.cos(np.radians(60.4))  # one fixed scale, so a place always gets the same cell
HEADINGS = 8
MEMORY_MARGIN = 1.2        # the map may claim at most this much more curvature than was measured
MEMORY_PASSES = 3          # latest passes kept per cell
MEMORY_RECORD = np.dtype([("cell", "<i8"), ("curvature", "<f4")])
MEMORY_SURPLUS = 100000    # outdated passes in the file before it is rewritten
MEMORY_WRITE_SIZE = 200    # passes collected before they are written, about 4 km

# (north, east, heading) of the cells to try when the exact one is unknown: map kinks and GPS errors
NEIGHBORS = [(0, 0, 45), (0, 0, -45)]
NEIGHBORS += [(north, east, heading) for north in (-1, 0, 1) for east in (-1, 0, 1) if north or east for heading in (0, 45, -45)]


def road_cell(latitude, longitude, heading, north=0, east=0):
  """One number per CELL_SIZE square and direction of travel."""
  row = np.round(latitude * METERS_PER_DEGREE / CELL_SIZE).astype(np.int64) + north
  column = np.round(longitude * CELL_LONGITUDE_SCALE / CELL_SIZE).astype(np.int64) + east
  direction = np.floor((heading + 180 / HEADINGS) % 360 / (360 / HEADINGS)).astype(np.int64) % HEADINGS
  return row * 4000000 + column * HEADINGS + direction


def point_curvature(x, y):
  """Curvature of the circle through each point and its two neighbours."""
  dx, dy = np.diff(x), np.diff(y)
  sides = np.hypot(dx[:-1], dy[:-1]) * np.hypot(dx[1:], dy[1:]) * np.hypot(x[2:] - x[:-2], y[2:] - y[:-2])
  curvature = np.zeros(len(x))
  curvature[1:-1] = 2 * np.abs(dx[:-1] * dy[1:] - dy[:-1] * dx[1:]) / np.maximum(sides, 1e-3)
  return np.minimum(curvature, 0.2)


def locate_car(x, y, distance, bearing):
  """Distance of the car, at (0, 0), along the road points. None when it is not on this road."""
  dx, dy, length = np.diff(x), np.diff(y), np.diff(distance)
  along = -(x[:-1] * dx + y[:-1] * dy) / length
  nearest = np.clip(along, 0, length)
  offset = np.hypot(x[:-1] + dx * nearest / length, y[:-1] + dy * nearest / length)

  # Skip road that leads another way, such as the far side of a hairpin.
  same_way = np.cos(np.arctan2(dx, dy) - np.radians(bearing)) > 0.5
  offset = np.where(same_way, offset, np.inf)
  i = int(np.argmin(offset))

  # mapd leaves out the first two points of the current road, so the car can still be before the first one.
  ahead = x[0] * np.sin(np.radians(bearing)) + y[0] * np.cos(np.radians(bearing))
  gap = np.hypot(x[0], y[0])
  if along[0] < 0 and ahead > 0.5 * gap and not offset[i] < min(gap, MAX_ROAD_OFFSET):
    return -gap
  return float(distance[i] + nearest[i]) if offset[i] <= MAX_ROAD_OFFSET else None


class CurveMemory:
  """Curvature the car measured on earlier drives. The file is a list of passes, oldest first."""
  def __init__(self, path):
    self.path = path

    self.blinker_distance = 0.
    self.travelled = 0.

    self.measured = []
    self.pending = {}

    self.load()

  def load(self):
    rows = np.zeros(0, MEMORY_RECORD)
    try:
      if self.path.is_file():
        # Losing power during a write can leave half a record, which would shift everything after it.
        size = self.path.stat().st_size
        if size % MEMORY_RECORD.itemsize:
          os.truncate(self.path, size - size % MEMORY_RECORD.itemsize)
        rows = np.fromfile(self.path, MEMORY_RECORD)
    except OSError:
      cloudlog.exception("could not read the curve memory")
    rows = rows[np.isfinite(rows["curvature"])]
    rows = rows[np.argsort(rows["cell"], kind="stable")]

    last = np.flatnonzero(np.diff(rows["cell"], append=np.iinfo(np.int64).max))
    count = np.diff(last, prepend=-1)

    self.cells = rows["cell"][last]
    self.passes = np.minimum(count, MEMORY_PASSES)

    # The straightest pass: one that turned off here must not slow the ones that go straight on.
    self.curvature = rows["curvature"][last].astype(float)
    for i in range(1, MEMORY_PASSES):
      earlier = count > i
      self.curvature[earlier] = np.minimum(self.curvature[earlier], rows["curvature"][last[earlier] - i])

    if len(rows) - np.sum(self.passes) > MEMORY_SURPLUS:
      newer_passes = np.repeat(last, count) - np.arange(len(rows))
      self.rewrite(rows[newer_passes < MEMORY_PASSES])

  def rewrite(self, rows):
    temp_path = self.path.with_name(self.path.name + ".tmp")
    try:
      with open(temp_path, "wb") as file:
        file.write(rows.tobytes())
        file.flush()
        os.fsync(file.fileno())
      os.replace(temp_path, self.path)
    except OSError:
      cloudlog.exception("could not rewrite the curve memory")

  def get(self, cells):
    if not len(self.cells):
      return np.zeros(len(cells)), np.zeros(len(cells), int)
    i = np.minimum(np.searchsorted(self.cells, cells), len(self.cells) - 1)
    known = self.cells[i] == cells
    return np.where(known, self.curvature[i], 0.), np.where(known, self.passes[i], 0)

  def lookup(self, latitude, longitude, heading):
    """Curvature measured at each point, and from how many passes (0 = never driven)."""
    curvature, passes = self.get(road_cell(latitude, longitude, heading))
    for north, east, turn in NEIGHBORS:
      few = np.flatnonzero(passes < 2)
      if not len(few):
        break
      other_curvature, other_passes = self.get(road_cell(latitude[few], longitude[few], heading[few] + turn, north, east))
      better = other_passes > passes[few]
      curvature[few[better]] = other_curvature[better]
      passes[few[better]] = other_passes[better]
    return curvature, passes

  def record(self, gps_position, curvature, v_ego, blinker):
    step = v_ego * DT_MDL
    self.travelled += step

    # A cell is finished once it is far enough behind that no blinker followed it.
    for cell, (total, length, end) in list(self.pending.items()):
      if self.travelled - end >= BLINKER_MARGIN:
        self.measured.append((cell, total / length))
        del self.pending[cell]

    if blinker:
      self.pending.clear()
      self.blinker_distance = self.travelled + BLINKER_MARGIN
    elif gps_position and v_ego > CRUISING_SPEED and self.travelled >= self.blinker_distance:
      cell = int(road_cell(np.float64(gps_position["latitude"]), np.float64(gps_position["longitude"]), np.float64(gps_position["bearing"])))
      total, length, _ = self.pending.get(cell, (0., 0., 0.))
      self.pending[cell] = (total + abs(curvature) * step, length + step, self.travelled)

    # Also when slow, so the end of a drive is not lost.
    if self.measured and (v_ego <= CRUISING_SPEED or len(self.measured) >= MEMORY_WRITE_SIZE):
      rows = np.array(self.measured, MEMORY_RECORD)
      self.measured = []
      threading.Thread(target=self.append, args=(rows,), daemon=True).start()

  def append(self, rows):
    try:
      with open(self.path, "ab") as file:
        file.write(rows.tobytes())
    except OSError:
      cloudlog.exception("could not add to the curve memory")


class MapCurves:
  def __init__(self, CP):
    self.failed = False

    self.coast_accel = DEFAULT_COAST_ACCEL
    self.map_age = 0.
    self.map_changed = 0
    self.travelled = 0.

    self.road = None

    self.coast_map = None
    if CP.carName == "i30" and CP.enableGasInterceptor:
      from openpilot.selfdrive.car.i30.longitudinal_map import I30LongitudinalMap
      self.coast_map = I30LongitudinalMap()

    self.map_path = params_memory.get_param_path("MapCurvatures")
    self.memory = CurveMemory(CURVE_MEMORY_PATH)

    self.clear()

  def clear(self):
    self.curvature = 0.
    self.distance = 0.
    self.source = "None"
    self.speed = MAX_TARGET

  def update(self, gps_position, v_ego, set_speed, lateral_acceleration, sm, frogpilot_toggles):
    self.clear()
    if self.failed or not frogpilot_toggles.curve_speed_controller:
      return

    try:
      self.update_road(gps_position, v_ego)
      self.update_memory(gps_position, v_ego, sm)
      self.update_speed(v_ego, set_speed, lateral_acceleration, sm)
    except Exception:
      # The camera still slows down for curves, so an error here must not stop the process that plans the car's speed.
      cloudlog.exception("map curves failed and are off until the next drive")
      self.failed = True
      self.clear()

  def update_memory(self, gps_position, v_ego, sm):
    yaw_rate = sm["liveLocationKalman"].angularVelocityCalibrated.value
    if len(yaw_rate) == 3:
      blinker = sm["carState"].leftBlinker or sm["carState"].rightBlinker
      self.memory.record(gps_position, yaw_rate[2] / max(v_ego, CRUISING_SPEED), v_ego, blinker)

  def update_road(self, gps_position, v_ego):
    self.map_age += DT_MDL
    self.travelled += v_ego * DT_MDL

    if gps_position is None or self.map_age > MAP_TIMEOUT:
      self.road = None
    if gps_position is None:
      return

    # mapd rewrites the param even when the road ahead is unchanged, so the file time shows that it is alive.
    try:
      changed = os.stat(self.map_path).st_mtime_ns
    except FileNotFoundError:
      return
    if changed != self.map_changed:
      self.map_age = 0.
      self.map_changed = changed

      points = json.loads(params_memory.get("MapCurvatures") or "[]") or []
      self.road = self.read_road(points, gps_position)

  def read_road(self, points, gps_position):
    """Odometer distance and curvature of the road ahead, and where the curvature comes from earlier drives."""
    if len(points) < 3:
      return None

    latitude = np.array([point["latitude"] for point in points])
    longitude = np.array([point["longitude"] for point in points])
    x = (longitude - gps_position["longitude"]) * METERS_PER_DEGREE * np.cos(np.radians(gps_position["latitude"]))
    y = (latitude - gps_position["latitude"]) * METERS_PER_DEGREE

    separate = np.append(True, np.hypot(np.diff(x), np.diff(y)) > 0.1)
    x, y = x[separate], y[separate]
    if len(x) < 3:
      return None

    distance = np.append(0., np.cumsum(np.hypot(np.diff(x), np.diff(y))))
    car = locate_car(x, y, distance, gps_position["bearing"])
    if car is None:
      return None
    distance -= car

    near = (distance >= -2 * ARC_SPACING) & (distance <= GEOMETRY_LENGTH)
    x, y, distance = x[near], y[near], distance[near]
    if len(x) < 3 or distance[-1] <= ROAD_SPACING:
      return None

    # Nothing is trusted after a corner that looks like a junction or a roundabout.
    heading = np.unwrap(np.arctan2(np.diff(x), np.diff(y)))
    turn, turn_distance = np.abs(np.diff(heading)), distance[1:-1]
    turned = np.append(0., np.cumsum(turn))
    corner = turned[np.searchsorted(turn_distance, turn_distance + CORNER_LENGTH)] - turned[:-1] > np.radians(CORNER_ANGLE)
    corner &= turn_distance > 0
    end = turn_distance[np.argmax(corner)] - CORNER_LENGTH if np.any(corner) else np.inf

    ahead = np.arange(max(distance[0], 0.), min(distance[-1], MAX_LOOKAHEAD + LOOKAHEAD_RESERVE), ROAD_SPACING)

    def position(offset):
      return np.interp(ahead + offset, distance, x), np.interp(ahead + offset, distance, y)
    arc_x, arc_y = np.stack([position(offset) for offset in (-ARC_SPACING, 0., ARC_SPACING)], axis=1)
    sides = np.hypot(np.roll(arc_x, -1, axis=0) - arc_x, np.roll(arc_y, -1, axis=0) - arc_y).prod(axis=0)
    area = (arc_x[1] - arc_x[0]) * (arc_y[2] - arc_y[0]) - (arc_y[1] - arc_y[0]) * (arc_x[2] - arc_x[0])
    arc_curvature = 2 * np.abs(area) / np.maximum(sides, 1.)
    arc_curvature[(ahead - ARC_SPACING < distance[0]) | (ahead + ARC_SPACING > distance[-1])] = 0.

    curvature = np.minimum(np.interp(ahead, distance, point_curvature(x, y)), arc_curvature)
    curvature[ahead >= end] = 0.

    road_x, road_y = position(0.)
    road_latitude = gps_position["latitude"] + road_y / METERS_PER_DEGREE
    road_longitude = gps_position["longitude"] + road_x / (METERS_PER_DEGREE * np.cos(np.radians(gps_position["latitude"])))
    road_heading = np.degrees(np.interp(ahead, (distance[1:] + distance[:-1]) / 2, heading))
    measured, passes = self.memory.lookup(road_latitude, road_longitude, road_heading)

    remembered = (passes > 0) & (MEMORY_MARGIN * measured < curvature)
    curvature = np.where(remembered, MEMORY_MARGIN * measured, curvature)
    return self.travelled + ahead, curvature, remembered

  def update_speed(self, v_ego, set_speed, lateral_acceleration, sm):
    if self.coast_map is not None:
      orientation = sm["carControl"].orientationNED
      pitch = orientation[1] if len(orientation) == 3 else float("nan")
      coast_accel = self.coast_map.coast_accel(v_ego, sm["carState"].engineRpm, pitch)
      # Unknown during a gear change: keep the last value.
      if coast_accel is not None:
        self.coast_accel = coast_accel

    if self.road is None or v_ego <= CRUISING_SPEED:
      return
    if sm["controlsState"].enabled and set_speed >= MAX_SET_SPEED:
      self.source = "Fast Road"
      return

    position, curvature, remembered = self.road
    distance = position - self.travelled
    curves = np.flatnonzero((distance >= 0) & (distance <= MAX_LOOKAHEAD) & (curvature >= MIN_CURVATURE))
    if not len(curves):
      self.source = "Straight"
      return

    decel = float(np.clip(-COAST_FRACTION * self.coast_accel, *COAST_DECEL_LIMITS))
    coasting_distance = np.maximum(distance[curves] - v_ego * REACTION_TIME, 0)
    speed_squared = lateral_acceleration / curvature[curves] + 2 * decel * coasting_distance

    i = int(np.argmin(speed_squared))
    self.curvature = float(curvature[curves[i]])
    self.distance = float(distance[curves[i]])
    self.source = "Memory" if remembered[curves[i]] else "Map"
    self.speed = min(float(np.sqrt(speed_squared[i])), MAX_TARGET)
