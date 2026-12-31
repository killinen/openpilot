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


@pytest.fixture
def module(monkeypatch, tmp_path):
  # Load the module with its file in a temporary folder.
  errors = []
  dependencies = {
    "openpilot.common.realtime": {"DT_MDL": DT},
    "openpilot.common.swaglog": {"cloudlog": SimpleNamespace(exception=errors.append)},
    "openpilot.frogpilot.common.frogpilot_variables": {"LANE_HINTS_PATH": tmp_path / "lane_hints.bin"},
    "openpilot.frogpilot.controls.lib.map_curves": {"METERS_PER_DEGREE": METERS_PER_DEGREE},
  }
  for name, attributes in dependencies.items():
    stub = ModuleType(name)
    stub.__dict__.update(attributes)
    monkeypatch.setitem(sys.modules, name, stub)

  spec = importlib.util.spec_from_file_location("lane_hints", ROOT / "frogpilot/controls/lib/lane_hints.py")
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)

  # Write at once instead of in a thread.
  module.threading = SimpleNamespace(Thread=lambda target, args, daemon: SimpleNamespace(start=lambda: target(*args)))
  module.errors = errors
  module.file = tmp_path / "lane_hints.bin"
  return module


def drive(module, press=None, again=(0, 0), difference=0.8, driven=0., blinker=None, active=True, bearing=0., sideways=0.,
          start=0., gps=True, jitter=0., v_ego=V_EGO):
  """400 m along the road. The driver steers between the metres in `press`, the place is at 200 m. Returns the metres with a hint."""
  hints = module.LaneHints()
  hints.on = []
  for i, metres in enumerate(np.arange(start, 400., v_ego * DT)):
    along = metres + jitter * (-1)**i
    north = along * np.cos(np.radians(bearing)) - sideways * np.sin(np.radians(bearing))
    east = along * np.sin(np.radians(bearing)) + sideways * np.cos(np.radians(bearing))
    position = {"latitude": ORIGIN[0] + north / METERS_PER_DEGREE, "bearing": bearing,
                "longitude": ORIGIN[1] + east / (METERS_PER_DEGREE * np.cos(np.radians(ORIGIN[0])))}
    pressed = press is not None and (press[0] <= metres < press[1] or again[0] <= metres < again[1])
    signal = blinker is not None and blinker[0] <= metres < blinker[1]
    sm = {"carState": SimpleNamespace(leftBlinker=signal, rightBlinker=False, steeringPressed=pressed),
          "carControl": SimpleNamespace(latActive=active),
          "controlsState": SimpleNamespace(curvature=driven / v_ego**2, desiredCurvature=(driven - difference * pressed) / v_ego**2)}
    hints.update(position if gps else None, v_ego, sm)
    assert not hints.failed
    if hints.would_give:
      hints.on.append(metres)
  return hints


def records(module):
  return np.fromfile(module.file, module.RECORD) if module.file.is_file() else np.zeros(0, module.RECORD)


def learn(module, drives=2, **kwargs):
  for _ in range(drives):
    drive(module, press=(200, 230), **kwargs)


def test_correction_is_stored_70_m_before(module):
  drive(module, press=(200, 230))
  row, = records(module)
  assert (row["drive"], row["side"]) == (0, 1)
  assert (row["latitude"] - ORIGIN[0]) * METERS_PER_DEGREE == pytest.approx(130, abs=2)
  assert row["difference"] == pytest.approx(0.8)


@pytest.mark.parametrize("kwargs", [
  {"press": None},
  {"press": (200, 205)},                            # a bump
  {"press": (150, 390)},                            # steering for a long time
  {"press": (200, 230), "difference": 0.2},         # the driver agreed with the model
  {"press": (200, 230), "driven": 2.0},             # a real curve
  {"press": (200, 230), "active": False},
  {"press": (200, 230), "gps": False},
  {"press": (200, 230), "v_ego": 5.},
  {"press": (200, 230), "blinker": (170, 190)},     # just before
  {"press": (200, 230), "blinker": (210, 220)},     # meanwhile
  {"press": (200, 230), "blinker": (250, 280)},     # just after
  {"press": (30, 60)},                              # the drive began too close
])
def test_not_a_correction(module, kwargs):
  drive(module, **kwargs)
  assert len(records(module)) == 0


def test_two_corrections_close_together_are_one(module):
  drive(module, press=(200, 215), again=(235, 250))
  assert len(records(module)) == 1
  drive(module, press=(200, 215), again=(275, 290))
  assert len(records(module)) == 3


def test_hint_after_two_drives(module):
  learn(module, 1)
  assert not drive(module).on
  learn(module, 1)
  hints = drive(module)
  assert hints.on[0] == pytest.approx(130, abs=3)
  assert hints.on[-1] == pytest.approx(230, abs=3)
  assert len(hints.on) == pytest.approx(100 / (V_EGO * DT), abs=3)  # without a break
  assert hints.side == 0  # cleared again


def test_keep_left(module):
  learn(module, difference=-0.8)
  assert module.LaneHints().places["side"].tolist() == [-1]


@pytest.mark.parametrize("bearing", [0., 90., 180., 243., -117.])
def test_any_direction(module, bearing):
  learn(module, bearing=bearing)
  assert drive(module, bearing=bearing).on[0] == pytest.approx(130, abs=3)


@pytest.mark.parametrize("kwargs", [
  {"sideways": 30.}, {"sideways": -30.},   # another road
  {"active": False}, {"gps": False},
  {"blinker": (100, 125)},                 # the driver takes the turn lane
  {"start": 160.},                         # too late
  {"v_ego": 5.},
])
def test_no_hint(module, kwargs):
  learn(module)
  assert not drive(module, **kwargs).on


def test_no_hint_the_other_way(module):
  learn(module)
  places = module.LaneHints().places
  places["bearing"] += 180
  hints = module.LaneHints()
  hints.places = places
  sm = {"carState": SimpleNamespace(leftBlinker=False, rightBlinker=False, steeringPressed=False), "carControl": SimpleNamespace(latActive=True),
        "controlsState": SimpleNamespace(curvature=0., desiredCurvature=0.)}
  hints.blinker_time = 10.
  hints.update({"latitude": places["latitude"][0], "longitude": places["longitude"][0], "bearing": 0.}, V_EGO, sm)
  assert not hints.would_give and hints.side == 0


def test_blinker_or_driver_ends_it(module):
  learn(module)
  assert drive(module, blinker=(160, 170)).on[-1] == pytest.approx(160, abs=2)
  assert drive(module, press=(180, 190)).on[-1] == pytest.approx(180, abs=2)


def test_once_per_pass_with_gps_noise(module):
  learn(module)
  on = np.array(drive(module, jitter=3.).on)
  assert np.all(np.diff(on) < 1.5 * V_EGO * DT) and len(on) < 110


def test_opposite_corrections_cancel(module):
  learn(module)
  learn(module, 1, difference=-0.8)
  assert not len(module.LaneHints().places)


def test_forgotten_when_mostly_not_needed(module):
  learn(module)
  hints = 0
  for _ in range(12):
    hints += bool(drive(module).on)
  assert hints == 7  # 2 of 8 drives is still a quarter, 2 of 9 is not
  assert (records(module)["side"] == 0).sum() == 7


def test_broken_file_and_errors(module):
  learn(module)
  with open(module.file, "ab") as file:
    file.write(b"half")
  assert len(module.LaneHints().places) == 1
  assert module.file.stat().st_size % module.RECORD.itemsize == 0

  hints = module.LaneHints()
  hints.update(None, V_EGO, {})
  assert hints.failed and module.errors
  assert not hints.would_give and hints.side == 0
  hints.update(None, V_EGO, {})
