import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest

DT = 0.05
METERS_PER_DEGREE = 111320.
ORIGIN = (61.0, 25.0)  # latitude, longitude
ROOT = Path(__file__).resolve().parents[4]
V_EGO = 20.
LIBRARY = "openpilot.frogpilot.controls.lib."


@pytest.fixture
def module(monkeypatch, tmp_path):
  # Load the modules with files in a temporary folder instead of the device's params.
  errors = []
  dependencies = {
    "openpilot.common.realtime": {"DT_MDL": DT},
    "openpilot.common.swaglog": {"cloudlog": SimpleNamespace(exception=errors.append)},
    "openpilot.frogpilot.common.frogpilot_variables": {"CAMERA_CURVES_PATH": tmp_path / "camera_curves.bin", "CRUISING_SPEED": 5,
                                                       "CURVE_MEMORY_PATH": tmp_path / "curve_memory.bin",
                                                       "DEFAULT_LATERAL_ACCELERATION": 2.0, "PLANNER_TIME": 10, "params": None, "params_memory": None},
  }
  for name, attributes in dependencies.items():
    stub = ModuleType(name)
    stub.__dict__.update(attributes)
    monkeypatch.setitem(sys.modules, name, stub)

  for name in ("curve_speed_controller", "map_curves", "camera_curves"):
    spec = importlib.util.spec_from_file_location(LIBRARY + name, ROOT / f"frogpilot/controls/lib/{name}.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)

  # Write at once instead of in a thread.
  module.threading = SimpleNamespace(Thread=lambda target, args, daemon: SimpleNamespace(start=lambda: target(*args)))
  module.errors = errors
  module.file = tmp_path / "camera_curves.bin"
  return module


def known_road(curvature=0., passes=3):
  return SimpleNamespace(lookup=lambda latitude, longitude, heading: (np.full(len(heading), curvature), np.full(len(heading), passes)))


def make_model(curve, v_ego=V_EGO):
  """A path that is straight, or bends from 40 m ahead."""
  time = 10 * (np.arange(33) / 32)**2
  position = v_ego * time
  return SimpleNamespace(orientationRate=SimpleNamespace(z=np.where(curve & (position > 40), v_ego / 60, 0.)),
                         position=SimpleNamespace(x=position), velocity=SimpleNamespace(x=np.full(33, v_ego)))


def drive(module, memory=None, camera=(100, 120), road=None, curvature=0., blinker=False, gps=True, north=0., bearing=0.,
          start=0., toggle=True, yaw_valid=True):
  """400 m north. The camera sees a curve between the metres in `camera`, the road has one in `road`. Returns where it would be ignored."""
  curves = module.CameraCurves(memory or known_road())
  ignored = []
  for metres in np.arange(start, 400., V_EGO * DT):
    position = {"latitude": ORIGIN[0] + (metres + north) / METERS_PER_DEGREE, "longitude": ORIGIN[1], "bearing": bearing}
    yaw_rate = V_EGO * curvature if road and road[0] <= metres < road[1] else 0.
    sm = {"carState": SimpleNamespace(leftBlinker=blinker, rightBlinker=False), "modelV2": make_model(camera[0] <= metres < camera[1]),
          "liveLocationKalman": SimpleNamespace(angularVelocityCalibrated=SimpleNamespace(value=[0., 0., yaw_rate] if yaw_valid else []))}
    curves.update(position if gps else None, V_EGO, 2.0, 1.0, sm, SimpleNamespace(curve_speed_controller=toggle))
    assert not curves.failed
    if curves.would_ignore:
      ignored.append(metres)
  return ignored


def records(module):
  return np.fromfile(module.file, module.RECORD) if module.file.exists() else np.zeros(0, module.RECORD)


def test_ignored_after_two_wrong_drives(module):
  assert not drive(module)
  assert not drive(module)
  ignored = drive(module)
  assert ignored[0] == pytest.approx(100) and ignored[-1] == pytest.approx(119)

  assert records(module)["drive"].tolist() == [0, 1, 2]
  assert np.all(records(module)["lateral_acceleration"] < module.WRONG_BELOW)


def test_twice_in_one_drive_counts_once(module):
  drive(module)
  with open(module.file, "ab") as file:
    file.write(records(module).tobytes())
  assert not drive(module)
  assert drive(module)


def test_right_once_is_never_ignored(module):
  drive(module, road=(150, 200), curvature=1 / 100)
  assert records(module)["lateral_acceleration"][0] > 3.
  for _ in range(4):
    assert not drive(module)


@pytest.mark.parametrize("memory", [known_road(passes=2), known_road(curvature=1 / 200)])
def test_road_must_be_known_and_straight(module, memory):
  for _ in range(4):
    assert not drive(module, memory)


@pytest.mark.parametrize("elsewhere", [{"north": 80.}, {"bearing": 180.}])
def test_other_place_or_direction(module, elsewhere):
  for _ in range(3):
    drive(module)
  assert drive(module)
  assert not drive(module, **elsewhere)


@pytest.mark.parametrize("unusable", [{"blinker": True}, {"gps": False}, {"yaw_valid": False}, {"toggle": False}, {"start": 390.}, {"camera": (0, 0)}])
def test_nothing_is_recorded(module, unusable):
  drive(module, **unusable)
  assert not len(records(module))


def test_road_is_judged_past_the_curve_the_camera_saw(module):
  # The camera saw it about 40 m ahead of 119 m: a curve much later was not the one it meant.
  drive(module, road=(300, 350), curvature=1 / 100)
  assert records(module)["lateral_acceleration"][0] < module.WRONG_BELOW


def test_half_a_record_is_removed(module):
  drive(module)
  with open(module.file, "ab") as file:
    file.write(b"half")
  drive(module)
  assert records(module)["drive"].tolist() == [0, 1]


def test_error_turns_it_off(module):
  curves = module.CameraCurves(known_road())
  curves.update(None, V_EGO, 2.0, 1.0, {}, SimpleNamespace(curve_speed_controller=True))
  assert curves.failed and not curves.would_ignore and curves.speed == module.MAX_TARGET
  assert module.errors
