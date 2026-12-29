"""Convert stored lateral tuning when the meaning of one steering unit changes.

TRQI used to command 10 Nm at steer 1.0 and reached 12 Nm by allowing 1.2. Now 1.0 is 12 Nm, so torque
that was tuned per unit has to be rescaled: latAccelFactor x 1.2 and friction / 1.2. The tune in the code
is, but the car can run on the values saved in the settings (SteerLatAccel, SteerFriction). Read in the new
unit, the old ones would steer 20% harder.

The saved default next to each setting (Steer*Stock) tells which unit it is in, also after a rollback or
after restoring an old backup. The legacy SSC backend keeps the old tune.
"""
from cereal import car, log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.i30.values import SSC_TORQUE_TUNE, TRQI_TORQUE_TUNE, i30_uses_trqi_steering


def _matches(value: float, reference: float) -> bool:
  return abs(value - reference) < 1e-3 * reference


def _convert_setting(params, key: str, old: float, new: float) -> None:
  if not _matches(params.get_float(f"{key}Stock"), old):
    return
  value = params.get_float(key)
  if value > 0.0:
    params.put(key, f"{value * new / old:.6f}")
  # Last, because it marks the setting as converted.
  params.put(f"{key}Stock", f"{params.get_float(f'{key}Stock') * new / old:.6f}")


def _convert_learned(params, old, new) -> None:
  """Keep what torqued has learned, and the CarParams it compares with to accept it."""
  cp_bytes = params.get("CarParamsPersistent")
  if cp_bytes is None:
    return
  with car.CarParams.from_bytes(cp_bytes) as reader:
    CP = reader.as_builder()
  if CP.carName != "i30" or CP.lateralTuning.which() != "torque" or not _matches(CP.lateralTuning.torque.latAccelFactor, old.LAT_ACCEL_FACTOR):
    return

  lat_accel_scale = new.LAT_ACCEL_FACTOR / old.LAT_ACCEL_FACTOR
  torque_scale = new.FRICTION / old.FRICTION
  cache = params.get("LiveTorqueParameters")
  if cache is not None:
    with log.Event.from_bytes(cache) as reader:
      event = reader.as_builder()
    ltp = event.liveTorqueParameters
    ltp.latAccelFactorRaw *= lat_accel_scale
    ltp.latAccelFactorFiltered *= lat_accel_scale
    ltp.frictionCoefficientRaw *= torque_scale
    ltp.frictionCoefficientFiltered *= torque_scale
    ltp.points = [[steer * torque_scale, lat_accel] for steer, lat_accel in ltp.points]
    params.put("LiveTorqueParameters", event.to_bytes())

  CP.lateralTuning.torque.latAccelFactor = new.LAT_ACCEL_FACTOR
  CP.lateralTuning.torque.friction = new.FRICTION
  params.put("CarParamsPersistent", CP.to_bytes())


def convert_stored_torque_tune(params) -> None:
  old, new = (SSC_TORQUE_TUNE, TRQI_TORQUE_TUNE) if i30_uses_trqi_steering() else (TRQI_TORQUE_TUNE, SSC_TORQUE_TUNE)
  _convert_setting(params, "SteerLatAccel", old.LAT_ACCEL_FACTOR, new.LAT_ACCEL_FACTOR)
  _convert_setting(params, "SteerFriction", old.FRICTION, new.FRICTION)
  try:
    _convert_learned(params, old, new)
  except Exception:
    # torqued ignores a cache that doesn't match and learns again.
    cloudlog.exception("i30: failed to convert the learned torque parameters")
