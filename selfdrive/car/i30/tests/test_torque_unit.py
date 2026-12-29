"""Steer 1.0 went from 10 to 12 Nm: stored tuning is converted once, so the car steers with the same torque."""
import pytest
from cereal import car, log

from openpilot.common.params import Params
from openpilot.selfdrive.car.i30 import torque_unit
from openpilot.selfdrive.car.i30.values import SSC_TORQUE_TUNE, TRQI_TORQUE_TUNE
from openpilot.selfdrive.car.interfaces import get_torque_params


@pytest.fixture
def params(tmp_path, monkeypatch):
  monkeypatch.setattr(torque_unit, "i30_uses_trqi_steering", lambda: True)
  return Params(str(tmp_path / "params"))


def save(params, lat_accel="2.220000", friction="0.140000", lat_accel_stock="2.220046", friction_stock="0.140399"):
  for key, value in (("SteerLatAccel", lat_accel), ("SteerLatAccelStock", lat_accel_stock),
                     ("SteerFriction", friction), ("SteerFrictionStock", friction_stock)):
    params.put(key, value)


def settings(params):
  return [params.get(k, encoding="utf8") for k in ("SteerLatAccel", "SteerLatAccelStock", "SteerFriction", "SteerFrictionStock")]


def save_learned(params, name="i30"):
  CP = car.CarParams.new_message(carName=name, carFingerprint="HYUNDAI_I30_GD_2014")
  CP.lateralTuning.init("torque")
  CP.lateralTuning.torque.latAccelFactor = SSC_TORQUE_TUNE.LAT_ACCEL_FACTOR
  CP.lateralTuning.torque.friction = SSC_TORQUE_TUNE.FRICTION
  params.put("CarParamsPersistent", CP.to_bytes())
  event = log.Event.new_message()
  ltp = event.init("liveTorqueParameters")
  ltp.liveValid = True
  ltp.version = 1
  ltp.latAccelFactorFiltered, ltp.latAccelOffsetFiltered, ltp.frictionCoefficientFiltered = 2.22, -0.3, 0.14
  ltp.points = [[0.36, 0.7], [-0.12, -0.3]]
  params.put("LiveTorqueParameters", event.to_bytes())


def test_the_two_tunes_are_the_same_torque():
  stock = get_torque_params()["HYUNDAI_I30_GD_2014"]
  assert (stock["LAT_ACCEL_FACTOR"], stock["FRICTION"]) == (SSC_TORQUE_TUNE.LAT_ACCEL_FACTOR, SSC_TORQUE_TUNE.FRICTION)
  assert TRQI_TORQUE_TUNE.LAT_ACCEL_FACTOR / 12 == pytest.approx(SSC_TORQUE_TUNE.LAT_ACCEL_FACTOR / 10, rel=1e-5)
  assert TRQI_TORQUE_TUNE.FRICTION * 12 == pytest.approx(SSC_TORQUE_TUNE.FRICTION * 10, rel=1e-5)


def test_saved_settings_are_converted_once(params):
  save(params)
  torque_unit.convert_stored_torque_tune(params)
  once = settings(params)
  assert [float(x) for x in once] == pytest.approx([2.664, 2.664055, 0.14 / 1.2, 0.116999], abs=2e-6)
  torque_unit.convert_stored_torque_tune(params)
  assert settings(params) == once


def test_unchanged_setting_still_equals_its_default(params):
  # The settings page follows a new default only when both texts match.
  save(params, lat_accel="2.220046", friction="0.140399")
  torque_unit.convert_stored_torque_tune(params)
  value, stock, friction, friction_stock = settings(params)
  assert value == stock and friction == friction_stock


def test_restored_old_backup_is_converted_again(params):
  save(params)
  save_learned(params)
  torque_unit.convert_stored_torque_tune(params)
  once, learned = settings(params), params.get("LiveTorqueParameters")
  save(params)
  torque_unit.convert_stored_torque_tune(params)
  assert settings(params) == once
  assert params.get("LiveTorqueParameters") == learned


def test_other_cars_and_empty_settings_are_left_alone(params):
  torque_unit.convert_stored_torque_tune(params)
  assert settings(params) == [None] * 4
  save(params, "1.630000", "0.070000", "1.800000", "0.150000")
  save_learned(params, name="toyota")
  before = settings(params), params.get("CarParamsPersistent"), params.get("LiveTorqueParameters")
  torque_unit.convert_stored_torque_tune(params)
  assert (settings(params), params.get("CarParamsPersistent"), params.get("LiveTorqueParameters")) == before


def test_switching_to_ssc_goes_back(params, monkeypatch):
  save(params)
  torque_unit.convert_stored_torque_tune(params)
  monkeypatch.setattr(torque_unit, "i30_uses_trqi_steering", lambda: False)
  torque_unit.convert_stored_torque_tune(params)
  assert [float(x) for x in settings(params)] == pytest.approx([2.22, 2.220046, 0.14, 0.140399], abs=3e-6)


def test_learned_values_are_converted_and_accepted_by_torqued(params, monkeypatch):
  from openpilot.selfdrive.locationd import torqued
  save_learned(params)
  torque_unit.convert_stored_torque_tune(params)
  with log.Event.from_bytes(params.get("LiveTorqueParameters")) as event:
    ltp = event.liveTorqueParameters
    assert [ltp.latAccelFactorFiltered, ltp.latAccelOffsetFiltered, ltp.frictionCoefficientFiltered] == pytest.approx([2.664, -0.3, 0.14 / 1.2], rel=1e-4)
    assert [x for point in ltp.points for x in point] == pytest.approx([0.3, 0.7, -0.1, -0.3], rel=1e-4)

  # What card does at the next start, with the CarParams the new code builds.
  params.put("CarParamsPrevRoute", params.get("CarParamsPersistent"))
  CP = car.CarParams.new_message(carName="i30", carFingerprint="HYUNDAI_I30_GD_2014")
  CP.lateralTuning.init("torque")
  CP.lateralTuning.torque.latAccelFactor = TRQI_TORQUE_TUNE.LAT_ACCEL_FACTOR
  CP.lateralTuning.torque.friction = TRQI_TORQUE_TUNE.FRICTION
  monkeypatch.setattr(torqued, "Params", lambda: params)
  assert torqued.TorqueEstimator(CP).filtered_params["latAccelOffset"].x == pytest.approx(-0.3)
