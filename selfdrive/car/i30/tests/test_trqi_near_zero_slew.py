"""TRQI near-zero slow slew: only in curves, catch-up keeps priority, off where the sim did not model it."""
from types import SimpleNamespace

import pytest
from cereal import car

from openpilot.selfdrive.car.i30.tests.test_steering_mode import controller_modules, new_controller
from openpilot.selfdrive.car.i30.tests.test_trqi_torque_limits import demand, state

V_EGO = 15.0
CURVE = 1.0 / V_EGO ** 2  # 1.0 m/s^2 desired lateral accel


def command(request_ncm, curvature=0.0, lane_change=False):
  cc = car.CarControl.new_message(latActive=True, leftBlinker=lane_change)
  cc.actuators.steer = request_ncm / 1200
  cc.actuators.curvature = curvature
  return cc.as_reader()


def run(controller, request_ncm, frames, curvature=0.0, lane_change=False, **kw):
  kw.setdefault('v_ego', V_EGO)
  return [demand(controller.update(command(request_ncm, curvature, lane_change), state(**kw), 0, SimpleNamespace())[1]) for _ in range(frames)]


def settled(module, tq, curvature):
  controller, _ = new_controller(module)
  run(controller, tq, 300, curvature)
  assert controller.last_trqi_tq == pytest.approx(tq)
  return controller


def steps(start, outputs):
  return [b - a for a, b in zip([start, *outputs], outputs, strict=False)]


@pytest.mark.parametrize('sign', [-1, 1])
def test_curve_unwind_slows_inside_zone_both_ways(tmp_path, monkeypatch, sign):
  _, values, module = controller_modules(tmp_path, monkeypatch, b'1')
  limits = values.TrqiSteerLimitParams
  controller = settled(module, sign*100, sign*CURVE)
  out = run(controller, -sign*150, 120, sign*CURVE)  # gap 250 < CATCHUP_GAP
  st = steps(sign*100, out)
  # Nominal 6 until the last applied command is inside the zone, then 2 through zero and beyond.
  assert st[:5] == [-sign*6]*5
  assert out[4] == sign*70
  assert all(abs(s) == limits.NEAR_ZERO_DELTA for s, prev in zip(st[5:], out[4:], strict=False) if abs(prev) < limits.NEAR_ZERO_ZONE)
  assert any(o * sign < 0 for o in out)  # crossed zero at the slow rate
  # Past the zone on the other side the nominal slew finishes the move.
  assert out[-1] == -sign*150
  assert not controller.trqi_near_zero_active


def test_straight_road_keeps_nominal_slew(tmp_path, monkeypatch):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, 100, 0.0)
  assert steps(100, run(controller, -100, 30, 0.0)) == [-6]*30
  # Just below the curve threshold stays nominal too.
  controller = settled(module, 50, 0.45 * CURVE)
  assert steps(50, run(controller, 0, 5, 0.45 * CURVE))[0] == -6


def test_catchup_keeps_priority_in_curve(tmp_path, monkeypatch):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, 0, CURVE)
  # Curve entry with a big gap: windup catch-up, not the slow zone.
  assert run(controller, 1000, 1, CURVE) == [15]


def test_engage_ramp_is_nominal(tmp_path, monkeypatch):
  _, values, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller, _ = new_controller(module)
  out = run(controller, 200, values.TrqiSteerLimitParams.CATCHUP_ENGAGE_FRAMES - 1, CURVE)
  assert steps(0, out)[:10] == [6]*10


@pytest.mark.parametrize('kw', [dict(lane_change=True), dict(pressed=True), dict(requested=True)])
def test_lane_change_and_driver_keep_nominal(tmp_path, monkeypatch, kw):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, 50, CURVE)
  assert steps(50, run(controller, 0, 3, CURVE, **kw)) == [-6]*3


@pytest.mark.parametrize('kw', [dict(pending=True), dict(snr_diff_mv=200.0)])
def test_unconfirmed_driver_signal_must_last(tmp_path, monkeypatch, kw):
  _, values, module = controller_modules(tmp_path, monkeypatch, b'1')
  confirm = values.TrqiSteerLimitParams.CATCHUP_DRIVER_CONFIRM_FRAMES
  controller = settled(module, 50, CURVE)
  assert steps(50, run(controller, 0, confirm + 2, CURVE, **kw)) == [-2]*(confirm - 1) + [-6]*3


@pytest.mark.parametrize('sign', [-1, 1])
def test_curve_exit_unwinds_early_then_slows(tmp_path, monkeypatch, sign):
  _, values, module = controller_modules(tmp_path, monkeypatch, b'1')
  limits = values.TrqiSteerLimitParams
  controller = settled(module, sign*250, sign*CURVE)
  out = run(controller, 0, 120, sign*CURVE)  # gap 250 < CATCHUP_GAP
  for prev, step in zip([sign*250, *out], steps(sign*250, out), strict=False):
    prev = abs(prev)
    fast = prev > limits.CATCHUP_UNWIND_MIN_TQ
    expected = 15 if fast else 6 if prev >= limits.NEAR_ZERO_ZONE else min(2, prev)
    assert step == -sign*expected
  assert out[-1] == 0


@pytest.mark.parametrize('start,target,curvature,kw', [
  (400, 301, CURVE, {}),                       # lag just below 100 does not boost
  (400, 150, 0.45 * CURVE, {}),                # near-straight road
  (400, 650, CURVE, {}),                       # windup keeps the 300 threshold
  (400, 150, CURVE, dict(lane_change=True)),
  (400, 150, CURVE, dict(pressed=True)),
  (400, 150, CURVE, dict(requested=True)),
])
def test_early_unwind_only_in_hands_off_curves(tmp_path, monkeypatch, start, target, curvature, kw):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, start, curvature)
  assert abs(run(controller, target, 1, curvature, **kw)[0] - start) == 6


def test_setpoint_is_low_passed(tmp_path, monkeypatch):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, 50, 0.0)
  # A step to 1 m/s^2 passes 0.5 after a few frames of the 50 ms filter, not at once.
  st = steps(50, run(controller, 0, 8, CURVE))
  assert st[0] == -6
  assert st[-1] == -2


def test_disengage_clears_state(tmp_path, monkeypatch):
  _, _, module = controller_modules(tmp_path, monkeypatch, b'1')
  controller = settled(module, 50, CURVE)
  run(controller, 0, 2, CURVE)
  assert controller.trqi_near_zero_active
  cc = car.CarControl.new_message(latActive=False)
  cc.actuators.curvature = CURVE
  controller.update(cc.as_reader(), state(v_ego=V_EGO), 0, SimpleNamespace())
  assert not controller.trqi_near_zero_active
