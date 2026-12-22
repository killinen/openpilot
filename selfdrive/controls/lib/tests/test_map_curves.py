import importlib.util
import json
import os
import sys
import time
from pathlib import Path
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

DT = 0.05
METERS_PER_DEGREE = 111320.
ORIGIN = (61.0, 25.0)  # latitude, longitude
ROOT = Path(__file__).resolve().parents[4]


def load(name, path):
  spec = importlib.util.spec_from_file_location(name, ROOT / path)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.fixture
def module(monkeypatch, tmp_path):
  # Load the module with files in a temporary folder instead of the device's params.
  params_memory = SimpleNamespace(get_param_path=lambda key: str(tmp_path / key), get=lambda key: (tmp_path / key).read_bytes())
  errors = []
  dependencies = {
    "openpilot.common.realtime": {"DT_MDL": DT},
    "openpilot.common.swaglog": {"cloudlog": SimpleNamespace(exception=errors.append)},
    "openpilot.frogpilot.common.frogpilot_variables": {"CRUISING_SPEED": 5, "CURVE_MEMORY_PATH": tmp_path / "curve_memory.bin", "DEFAULT_LATERAL_ACCELERATION": 2.0,
                                                       "PLANNER_TIME": 10, "params": None, "params_memory": params_memory},
  }
  for name, attributes in dependencies.items():
    stub = ModuleType(name)
    stub.__dict__.update(attributes)
    monkeypatch.setitem(sys.modules, name, stub)
  monkeypatch.setitem(sys.modules, "openpilot.frogpilot.controls.lib.curve_speed_controller",
                      load("curve_speed_controller_for_map", "frogpilot/controls/lib/curve_speed_controller.py"))

  module = load("map_curves_under_test", "frogpilot/controls/lib/map_curves.py")
  module.errors = errors
  module.folder = tmp_path
  return module


def to_position(x, y, bearing=0.):
  """Metres east and north of ORIGIN."""
  return {"latitude": ORIGIN[0] + y / METERS_PER_DEGREE,
          "longitude": ORIGIN[1] + x / (METERS_PER_DEGREE * np.cos(np.radians(ORIGIN[0]))), "bearing": bearing}


def curved_road(radius, start=300., length=None, spacing=10.):
  """Points of a road going north from 100 m behind the car, with a right-hand curve that starts `start` metres ahead."""
  length = np.pi / 2 * radius if length is None else length
  distance = np.arange(-100., start + length + 300., spacing)
  heading = np.clip(distance - start, 0, length) / radius
  x = np.append(0., np.cumsum(np.sin(heading[:-1]) * spacing))
  y = np.append(0., np.cumsum(np.cos(heading[:-1]) * spacing)) - 100.
  return x, y


def write_map(module, x, y):
  points = [{**to_position(a, b), "curvature": 0.} for a, b in zip(x, y, strict=True)]
  path = module.folder / "MapCurvatures"
  previous = path.stat().st_mtime_ns if path.exists() else 0
  path.write_text(json.dumps(points))
  os.utime(path, ns=(previous + 10**9, previous + 10**9))


def make_sm(enabled=True, blinker=False, yaw_rate=0., rpm=0.):
  return {"carControl": SimpleNamespace(orientationNED=[0., 0., 0.]),
          "carState": SimpleNamespace(engineRpm=rpm, leftBlinker=blinker, rightBlinker=False),
          "controlsState": SimpleNamespace(enabled=enabled),
          "liveLocationKalman": SimpleNamespace(angularVelocityCalibrated=SimpleNamespace(value=[0., 0., yaw_rate]))}


def make_curves(module, car="mock"):
  return module.MapCurves(SimpleNamespace(carName=car, enableGasInterceptor=True))


def update(curves, position="origin", v_ego=20., set_speed=22., toggle=True, **kwargs):
  position = to_position(0., 0.) if position == "origin" else position
  toggles = SimpleNamespace(curve_speed_controller=toggle)
  curves.update(position, v_ego, set_speed, 2.0, make_sm(**kwargs), toggles)
  assert not curves.failed
  return curves


def remember(module, x, y, heading, curvature, passes=1):
  positions = [to_position(a, b) for a, b in zip(x, y, strict=True)]
  latitude, longitude = (np.array([position[key] for position in positions]) for key in ("latitude", "longitude"))
  rows = np.zeros(len(x), module.MEMORY_RECORD)
  rows["cell"] = module.road_cell(latitude, longitude, np.asarray(heading))
  rows["curvature"] = curvature
  with open(module.folder / "curve_memory.bin", "ab") as file:
    file.write(np.tile(rows, passes).tobytes())


def road_heading(x, y):
  return np.degrees(np.arctan2(np.gradient(x), np.gradient(y)))


@pytest.mark.parametrize("radius", [40., 80., 200.])
def test_curve_ahead(module, radius):
  write_map(module, *curved_road(radius))
  curves = update(make_curves(module))
  assert curves.source == "Map"
  assert curves.curvature == pytest.approx(1 / radius, rel=0.1)
  assert curves.distance == pytest.approx(300., abs=30.)
  coasting = 2 * 0.12 * (curves.distance - 20. * 0.75)
  assert curves.speed == pytest.approx((2.0 / curves.curvature + coasting)**0.5, rel=1e-3)


def test_speed_falls_towards_curve_and_never_below_it(module):
  write_map(module, *curved_road(80.))
  curves = make_curves(module)
  speeds = []
  for y in np.arange(0., 330., 1.):  # 20 m/s
    if y % 20 == 0:
      write_map(module, *curved_road(80.))
    speeds.append(update(curves, to_position(0., y)).speed)
  assert np.all(np.diff(speeds) < 0.3)
  assert min(speeds) == pytest.approx((2.0 * 80.)**0.5, rel=0.06)


def test_straight_and_gentle_roads_do_not_limit(module):
  for radius in (1e6, 500.):
    write_map(module, *curved_road(radius))
    curves = update(make_curves(module))
    assert (curves.source, curves.speed) == ("Straight", module.MAX_TARGET)


def test_single_kink_is_softened(module):
  # One point drawn 3 m off a straight road looks like a tight curve from its neighbours alone.
  y = np.arange(-100., 600., 10.)
  x = np.where(y == 200., 3., 0.)
  assert module.point_curvature(x, y).max() > 1 / 20
  write_map(module, x, y)
  assert update(make_curves(module)).curvature < 1 / 100


def test_nothing_after_a_junction_corner(module):
  # Right-angle turn 150 m ahead, tight curve after it.
  x, y = curved_road(50., start=100.)
  before = np.arange(-100., 150., 10.)
  write_map(module, np.append(np.zeros(len(before)), y + 100.), np.append(before, np.full(len(x), 150.) + x))
  assert update(make_curves(module)).source == "Straight"


def test_earlier_drives_overrule_a_map_kink(module):
  x, y = curved_road(80.)
  write_map(module, x, y)
  remember(module, x, y, road_heading(x, y), 1 / 150.)
  curves = update(make_curves(module))
  assert curves.source == "Memory"
  assert curves.curvature == pytest.approx(1.2 / 150., rel=1e-3)


def test_earlier_drives_cannot_add_a_curve(module):
  x, y = curved_road(1e6)
  write_map(module, x, y)
  remember(module, x, y, road_heading(x, y), 1 / 50.)
  assert update(make_curves(module)).source == "Straight"


def test_other_direction_is_not_remembered(module):
  x, y = curved_road(80.)
  write_map(module, x, y)
  remember(module, x, y, road_heading(x, y) + 180., 0.)
  assert update(make_curves(module)).source == "Map"


def test_straightest_of_the_last_three_passes(module):
  for curvature in (0.001, 0.02, 0.005, 0.03):  # oldest first, the first one is too old
    remember(module, [0.], [0.], [0.], curvature)
  memory = module.CurveMemory(module.folder / "curve_memory.bin")
  position = to_position(0., 0.)
  curvature, passes = memory.lookup(*(np.array([position[key]]) for key in ("latitude", "longitude", "bearing")))
  assert curvature[0] == pytest.approx(0.005)
  assert passes[0] == 3


def test_no_position_no_map_or_wrong_road(module):
  curves = make_curves(module)
  assert update(curves).source == "None"  # param not written yet
  write_map(module, [], [])
  assert update(curves).source == "None"

  write_map(module, *curved_road(80.))
  assert update(curves, to_position(200., 0.)).source == "None"     # another road
  write_map(module, *curved_road(80.))
  assert update(curves, to_position(0., 0., 180.)).source == "None"  # driving away from the curve
  write_map(module, *curved_road(80.))
  assert update(curves).source == "Map"
  assert update(curves, None).source == "None"
  assert curves.speed == module.MAX_TARGET


def test_old_map_message_is_dropped(module):
  write_map(module, *curved_road(80.))
  curves = make_curves(module)
  for _ in range(int(2.5 / DT)):
    assert update(curves).source == "Map"
  for _ in range(int(1.0 / DT)):
    update(curves)
  assert curves.source == "None"


def test_car_before_the_first_point(module):
  # mapd leaves out the first two points of the road the car is on.
  x, y = curved_road(80.)
  write_map(module, x[y > 60.], y[y > 60.])
  assert update(make_curves(module)).distance == pytest.approx(300., abs=35.)


def test_left_out_at_high_set_speed(module):
  write_map(module, *curved_road(80.))
  curves = make_curves(module)
  assert update(curves, set_speed=100 / 3.6).source == "Fast Road"
  assert curves.speed == module.MAX_TARGET
  assert update(curves, set_speed=90 / 3.6).source == "Map"
  assert update(curves, set_speed=100 / 3.6, enabled=False).source == "Map"  # the set speed means nothing when the driver drives


def test_i30_uses_its_own_coasting(module, monkeypatch):
  name = "openpilot.selfdrive.car.i30.longitudinal_map"
  monkeypatch.setitem(sys.modules, name, load("longitudinal_map_for_map", "selfdrive/car/i30/longitudinal_map.py"))
  write_map(module, *curved_road(80.))
  curves = make_curves(module, "i30")
  assert curves.coast_accel == module.DEFAULT_COAST_ACCEL
  unknown = update(curves).speed
  fourth = update(curves, rpm=20. * 130.6).speed
  assert -0.6 < curves.coast_accel < -0.45
  slowing = 0.3 * -curves.coast_accel
  assert fourth == pytest.approx((2.0 / curves.curvature + 2 * slowing * (curves.distance - 20. * 0.75))**0.5, rel=1e-3)
  assert fourth > unknown + 0.3                         # it can lift off later
  assert update(curves).speed == pytest.approx(fourth, rel=1e-2)  # gear change: keeps the last value


def drive_straight(module, curves, length, v_ego=20., start=0., **kwargs):
  for y in np.arange(start, start + length, v_ego * DT):
    update(curves, to_position(0., y), v_ego=v_ego, **kwargs)


def read_memory(module, wanted):
  path = module.folder / "curve_memory.bin"
  for _ in range(100):  # written by a thread
    if path.exists() and path.stat().st_size >= wanted * module.MEMORY_RECORD.itemsize:
      break
    time.sleep(0.02)
  return np.fromfile(path, module.MEMORY_RECORD) if path.exists() else np.zeros(0, module.MEMORY_RECORD)


def test_records_curvature_and_uses_it_on_the_next_drive(module):
  curves = make_curves(module)
  drive_straight(module, curves, 1000., yaw_rate=0.2)
  assert not (module.folder / "curve_memory.bin").exists()  # nothing is written at speed yet
  update(curves, to_position(0., 1000.), v_ego=3.)

  rows = read_memory(module, 47)
  assert 45 <= len(rows) <= 51  # one per 20 m, without the last 50 m
  assert np.allclose(rows["curvature"], 0.01)
  assert len(np.unique(rows["cell"])) == len(rows)

  memory = make_curves(module).memory
  position = to_position(0., 500.)
  curvature, passes = memory.lookup(*(np.array([position[key]]) for key in ("latitude", "longitude", "bearing")))
  assert (curvature[0], passes[0]) == (pytest.approx(0.01), 1)


def test_does_not_record_around_a_blinker(module):
  curves = make_curves(module)
  drive_straight(module, curves, 300.)
  drive_straight(module, curves, 100., start=300., blinker=True)
  drive_straight(module, curves, 300., start=400.)
  update(curves, to_position(0., 700.), v_ego=3.)
  rows = read_memory(module, 20)
  north = np.array([to_position(0., y)["latitude"] for y in range(260, 440, 10)])
  blocked = module.road_cell(north, np.full(len(north), ORIGIN[1]), np.zeros(len(north)))
  assert len(rows) >= 20
  assert not set(rows["cell"]) & set(blocked[1:-1])


def test_half_written_record_is_repaired(module):
  path = module.folder / "curve_memory.bin"
  remember(module, [0., 0.], [0., 100.], [0., 0.], 0.01)
  with open(path, "ab") as file:
    file.write(b"12345")
  assert len(module.CurveMemory(path).cells) == 2
  assert path.stat().st_size == 2 * module.MEMORY_RECORD.itemsize


def test_file_is_rewritten_without_outdated_passes(module, monkeypatch):
  monkeypatch.setattr(module, "MEMORY_SURPLUS", 10)
  path = module.folder / "curve_memory.bin"
  for i in range(20):
    remember(module, [0., 0.], [0., 100.], [0., 0.], 0.001 * (i + 1))
  before = module.CurveMemory(path)
  assert path.stat().st_size == 6 * module.MEMORY_RECORD.itemsize
  after = module.CurveMemory(path)
  assert np.array_equal(before.cells, after.cells)
  assert np.allclose(after.curvature, 0.018)
  assert np.array_equal(before.curvature, after.curvature)


def test_an_error_turns_it_off_without_raising(module):
  curves = make_curves(module)
  (module.folder / "MapCurvatures").write_text("not json")
  toggles = SimpleNamespace(curve_speed_controller=True)
  curves.update(to_position(0., 0.), 20., 22., 2.0, make_sm(), toggles)
  assert curves.failed and len(module.errors) == 1
  assert (curves.source, curves.speed) == ("None", module.MAX_TARGET)
  curves.update(to_position(0., 0.), 20., 22., 2.0, make_sm(), toggles)
  assert len(module.errors) == 1


def test_off_with_the_curve_speed_controller(module):
  write_map(module, *curved_road(80.))
  assert update(make_curves(module), toggle=False).source == "None"
