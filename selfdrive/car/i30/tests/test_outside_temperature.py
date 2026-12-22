"""The outside temperature is optional: without its message it must be invalid, not 0 C."""
from collections import defaultdict
from types import SimpleNamespace

import pytest
from cereal import car

from openpilot.selfdrive.car.i30 import carstate


@pytest.mark.parametrize(("received", "temperature", "valid"), [
  (True, -4.5, True),
  (True, 0., True),
  (False, 0., False),
  (True, -40., False),  # raw 0x00
  (True, 87.5, False),  # raw 0xFF
])
def test_outside_temperature(received, temperature, valid):
  vl, ts_nanos = defaultdict(lambda: defaultdict(float)), defaultdict(lambda: defaultdict(int))
  vl["FATC"]["CR_Fatc_OutTemp"] = temperature
  ts_nanos["FATC"]["CR_Fatc_OutTemp"] = int(received)
  cp = SimpleNamespace(vl=vl, vl_all=defaultdict(lambda: defaultdict(list)), ts_nanos=ts_nanos, can_valid=True)
  _, fp_ret = carstate.CarState(car.CarParams.new_message(), None).update_i30(cp, cp)
  assert fp_ret.outsideTemperatureValid == valid
  assert fp_ret.outsideTemperature == pytest.approx(temperature)
