"""Either brake signal counts: EMS2 reports a light press before EMS_DCT2 does."""
from collections import defaultdict
from types import SimpleNamespace

import pytest
from cereal import car

from openpilot.selfdrive.car.i30 import carstate


@pytest.mark.parametrize("ems_dct2,ems2,pressed", [
  (1, 1, False),  # released
  (0, 1, False),
  (0, 2, True),   # light press
  (2, 2, True),
  (1, 2, True),
  (2, 1, True),
])
def test_either_brake_signal_counts(ems_dct2, ems2, pressed):
  vl = defaultdict(lambda: defaultdict(float))
  vl["EMS_DCT2"]["BRAKE_ACT"] = ems_dct2
  vl["EMS2"]["BRAKE_ACT"] = ems2
  cp = SimpleNamespace(vl=vl, vl_all=defaultdict(lambda: defaultdict(list)),
                       ts_nanos=defaultdict(lambda: defaultdict(int)), can_valid=True)
  ret, _ = carstate.CarState(car.CarParams.new_message(), None).update_i30(cp, cp)
  assert ret.brakePressed == pressed
