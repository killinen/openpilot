import importlib.util
import os
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest


@pytest.fixture
def cruise(monkeypatch):
  # Isolate speed arbitration from persistent settings, map access and training.
  def noop(*args):
    pass

  dependencies = {
    "openpilot.frogpilot.common.frogpilot_variables": {"CRUISING_SPEED": 5, "PLANNER_TIME": 10},
    "openpilot.frogpilot.controls.lib.curve_speed_controller": {"CurveSpeedController": noop},
    "openpilot.frogpilot.controls.lib.speed_limit_controller": {"SpeedLimitController": noop},
  }
  for name, attributes in dependencies.items():
    module = ModuleType(name)
    module.__dict__.update(attributes)
    monkeypatch.setitem(sys.modules, name, module)

  path = Path(__file__).resolve().parents[4] / "frogpilot/controls/lib/frogpilot_vcruise.py"
  spec = importlib.util.spec_from_file_location("frogpilot_vcruise_under_test", path)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)

  planner = SimpleNamespace(frogpilot_acceleration=SimpleNamespace(min_accel=-1.), cem=SimpleNamespace(stop_light_detected=False), model_stopped=False,
                            road_curvature_detected=True, model_length=100, map_curves=SimpleNamespace(update=noop),
                            camera_curves=SimpleNamespace(update=noop))
  controller = module.FrogPilotVCruise(planner)
  controller.csc = SimpleNamespace(target=20., target_set=True, update_target=noop, log_data=noop, get_curve_decel=noop,
                                   get_target_lateral_acceleration=noop)
  controller.slc = SimpleNamespace(target=15., approach_speed=0., offset=0., overridden_speed=0., update_limits=noop, update_override=noop)
  sm = {
    "controlsState": SimpleNamespace(enabled=True, vCruiseCluster=108.),
    "carState": SimpleNamespace(vEgoCluster=20., gasPressed=False, standstill=False),
    "frogpilotCarState": SimpleNamespace(accelPressed=False, dashboardSpeedLimit=0.),
    "frogpilotNavigation": SimpleNamespace(navigationSpeedLimit=0.),
    "carControl": SimpleNamespace(longActive=True),
  }
  toggles = SimpleNamespace(force_stops=False, curve_speed_controller=True, speed_limit_controller=True, show_speed_limits=True)
  return controller, sm, toggles


@pytest.mark.parametrize(("csc", "set_speed", "limit", "expected", "controlling"), [
  (25., 30., 15., 15., False),  # Map limit below the curve target.
  (25., 15., 30., 15., False),  # Set speed below the curve target.
  (10., 30., 15., 10., True),
  (15., 30., 15., 15., False),  # A tied curve does not lower the cap.
  (15., 15., 30., 15., False),
  (5., 30., 15., 5., True),    # Curve floor must not fall back to cruise.
  (10., 30., 5., 5., False),   # Map limit at the same supported boundary.
  (10., 30., 0., 10., True),   # Missing map limit.
])
def test_lowest_target_controls_speed(cruise, csc, set_speed, limit, expected, controlling):
  controller, sm, toggles = cruise
  controller.csc.target = csc
  controller.slc.target = limit
  result = controller.update(None, 0, True, set_speed, 20., sm, toggles)
  assert result == pytest.approx(expected)
  assert controller.csc_controlling_speed is controlling


def test_curve_floor_remains_active_across_updates(cruise):
  controller, sm, toggles = cruise
  for target in (5.1, 5., 5., 5.1):
    controller.csc.target = target
    assert controller.update(None, 0, True, 30., 20., sm, toggles) == pytest.approx(target)
    assert controller.csc_controlling_speed


def test_curve_above_set_speed_with_slc_disabled(cruise):
  controller, sm, toggles = cruise
  toggles.speed_limit_controller = False
  assert controller.update(None, 0, True, 15., 20., sm, toggles) == pytest.approx(15.)
  assert not controller.csc_controlling_speed


def test_offset_cluster_correction_and_driver_override_preserve_caps(cruise):
  controller, sm, toggles = cruise
  controller.csc.target = 25.
  controller.slc.offset = 2.
  sm["carState"].vEgoCluster = 21.
  assert controller.update(None, 0, True, 30., 20., sm, toggles) == pytest.approx(16.)
  assert not controller.csc_controlling_speed

  controller.slc.overridden_speed = 40.
  assert controller.update(None, 0, True, 24., 20., sm, toggles) == pytest.approx(24.)
  assert not controller.csc_controlling_speed


def test_curve_status_clears_when_curve_ends(cruise):
  controller, sm, toggles = cruise
  controller.csc.target = 10.
  assert controller.update(None, 0, True, 30., 20., sm, toggles) == pytest.approx(10.)
  assert controller.csc_controlling_speed
  controller.csc.target = 40.  # The curve no longer limits speed.
  assert controller.update(None, 0, True, 30., 20., sm, toggles) == pytest.approx(15.)
  assert not controller.csc_controlling_speed


def test_curve_status_clears_when_disengaged(cruise):
  controller, sm, toggles = cruise
  controller.csc.target = 10.
  sm["controlsState"].enabled = False
  assert controller.update(None, 0, True, 30., 20., sm, toggles) == pytest.approx(15.)
  assert not controller.csc_controlling_speed
  assert not controller.csc.target_set


def test_forced_stop_takes_precedence_over_curve_status(cruise):
  controller, sm, toggles = cruise
  controller.frogpilot_planner.cem.stop_light_detected = True
  controller.frogpilot_planner.model_stopped = True
  controller.csc.target = 10.
  controller.force_stop_timer = 1.
  controller.tracked_model_length = 20.
  toggles.force_stops = True
  assert controller.update(None, 0, True, 30., 20., sm, toggles) < 5.
  assert controller.forcing_stop
  assert not controller.csc_controlling_speed


def test_map_curves_get_the_speed_without_a_curve(cruise):
  controller, sm, toggles = cruise
  seen = []
  controller.frogpilot_planner.map_curves.update = lambda *args: seen.append(args[2])
  controller.csc.target = 10.
  controller.update(None, 0, True, 30., 20., sm, toggles)  # Map limit 15 m/s.
  toggles.speed_limit_controller = False
  controller.update(None, 0, True, 30., 20., sm, toggles)
  assert seen == [pytest.approx(15.), pytest.approx(30.)]


@pytest.fixture
def sign(cruise, monkeypatch, tmp_path):
  controller, sm, toggles = cruise
  point = tmp_path / "NextMapSpeedLimit"
  point.write_text('{"speedlimit": 15, "latitude": 60, "longitude": 25}')
  memory = SimpleNamespace(get_param_path=lambda key: point, get_float=lambda key: 25.,
                           get=lambda key: point.read_text(), get_bool=lambda key: False, remove=lambda key: None)
  variables = sys.modules["openpilot.frogpilot.common.frogpilot_variables"]
  variables.params_memory = memory
  variables.params = SimpleNamespace(get=lambda *args, **kwargs: None, get_float=lambda key: 25., put_float_nonblocking=lambda *args: None)
  utilities = ModuleType("frogpilot_utilities")
  utilities.calculate_bearing_offset = utilities.is_url_pingable = None
  utilities.calculate_distance_to_point = lambda *args: memory.distance
  monkeypatch.setitem(sys.modules, "openpilot.frogpilot.common.frogpilot_utilities", utilities)
  path = Path(__file__).resolve().parents[4] / "frogpilot/controls/lib/speed_limit_controller.py"
  spec = importlib.util.spec_from_file_location("speed_limit_controller_under_test", path)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  controller.slc = module.SpeedLimitController()
  controller.slc.target = 25.
  controller.csc.target = 40.
  sm["frogpilotCarState"].decelPressed = False
  sm["carState"].vEgoCluster = 25.
  toggles.__dict__.update(speed_limit_controller_override_manual=True, slc_early_slowdown=True, map_speed_lookahead_lower=0, map_speed_lookahead_higher=0,
                          speed_limit_priority_highest=False, speed_limit_priority_lowest=False,
                          speed_limit_priority1="Navigation", speed_limit_priority2="Map Data", speed_limit_priority3="Dashboard",
                          speed_limit_confirmation_lower=False, speed_limit_confirmation_higher=False, is_metric=True,
                          **{f"speed_limit_offset{i}": 0. for i in range(1, 8)})

  def update(distance):
    memory.distance = distance
    gps = {"latitude": 60., "longitude": 25.} if distance is not None else None
    return controller.update(gps, 0, True, 30., 25., sm, toggles)

  return update, point, memory


def test_approach_speed_profile(cruise, sign):
  controller, sm, toggles = cruise
  update, point, memory = sign
  assert [update(d) for d in (300, 180, 100, 50, 0)] == pytest.approx([25, 485**.5, 325**.5, 15, 15])
  assert controller.slc_target == 25
  toggles.speed_limit_offset3 = 2.
  sm["carState"].vEgoCluster = 26.
  assert update(0) == 16.
  controller.frogpilot_planner.frogpilot_acceleration.min_accel = -.5
  assert update(150) == pytest.approx(356**.5)
  controller.csc.target = 12.
  assert update(0) == 12.
  assert controller.csc_controlling_speed


def test_approach_requires_current_map_and_permission(cruise, sign):
  controller, sm, toggles = cruise
  update, point, memory = sign
  toggles.slc_early_slowdown = False
  assert update(30) == 25
  toggles.map_speed_lookahead_lower = 2
  assert update(30) == 15
  toggles.map_speed_lookahead_lower = 0
  toggles.slc_early_slowdown = True
  assert update(30) == 15
  assert update(None) == 25
  sm["frogpilotNavigation"].navigationSpeedLimit = 23.
  assert update(30) == 23
  sm["frogpilotNavigation"].navigationSpeedLimit = 0.
  controller.slc.overridden_speed = 28.
  assert update(30) == 28
  controller.slc.overridden_speed = 0.
  os.utime(point, (1, 1))
  assert update(30) == 25
  for data in ('{', '{}', '{"speedlimit": 30, "latitude": 60, "longitude": 25}', '{"speedlimit": 12, "latitude": 99, "longitude": 25}'):
    point.write_text(data)
    assert update(30) == 25


@pytest.mark.parametrize("accept", [False, True])
def test_early_confirmation(cruise, sign, accept):
  controller, sm, toggles = cruise
  update, point, memory = sign
  toggles.speed_limit_confirmation_lower = True
  assert update(150) == 25
  assert controller.slc.unconfirmed_speed_limit == 15
  sm["frogpilotCarState"].decelPressed = not accept
  memory.get_bool = lambda key: accept
  assert update(100) == pytest.approx(325**.5 if accept else 25)
  assert update(10) == (15 if accept else 25)
  assert controller.slc_approach_distance == (10 if accept else -1)


def test_sign_indicator_follows_active_cap(cruise, sign):
  controller, sm, toggles = cruise
  update, point, memory = sign
  for distance, expected in [(300, -1), (180, 180), (70, 70), (0, 0), (None, -1)]:
    update(distance)
    assert controller.slc_approach_distance == expected

  controller.csc.target = 12.
  update(50)
  assert controller.slc_approach_distance == -1
  controller.csc.target = 40.
  sm["carControl"].longActive = False
  update(50)
  assert controller.slc_approach_distance == -1
  sm["carControl"].longActive = True
  update(50)
  assert controller.slc_approach_distance == 50
  point.write_text('{}')
  update(0)
  assert controller.slc_approach_distance == -1
