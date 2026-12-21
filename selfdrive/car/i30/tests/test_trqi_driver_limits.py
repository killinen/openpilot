"""Host-side TRQI driver torque limit, the same rule Panda enforces on 0x232.

Panda blocks a frame that breaks the rule, and the TRQI then sees a counter gap, so the
host must never send one. These cases mirror panda/tests/safety/test_hyundai_community.py.
"""
import pytest

from openpilot.selfdrive.car.i30.carcontroller import apply_trqi_driver_torque_limits
from openpilot.selfdrive.car.i30.carstate import trqi_driver_torque_ncm
from openpilot.selfdrive.car.i30.values import TrqiSteerLimitParams as P

REST = (2.400, 2.495)  # SNR1, SNR2 at rest: the firmware's -95 mV zero


def snr(driver_ncm):
  """SNR volts whose difference reads as driver_ncm."""
  return REST[0] + driver_ncm * P.SNR_MV_PER_NM / 100000.0, REST[1]


def test_rest_reads_zero_and_342_mv_is_one_nm():
  assert trqi_driver_torque_ncm(*REST) == 0
  assert trqi_driver_torque_ncm(REST[0] + 0.3425, REST[1]) == 100
  assert trqi_driver_torque_ncm(REST[0] - 0.3425, REST[1]) == -100


@pytest.mark.parametrize("driver", [0, 100, -100, 500, -500, 1000])
def test_decode_round_trips(driver):
  assert abs(trqi_driver_torque_ncm(*snr(driver)) - driver) <= 1


@pytest.mark.parametrize("driver", [0, 300, -100, 1000])
def test_no_limit_without_opposing_effort_above_one_nm(driver):
  assert apply_trqi_driver_torque_limits(1200, 1200, driver) == (1200, False)
  assert apply_trqi_driver_torque_limits(-1200, -1200, -driver) == (-1200, False)


def test_opposing_driver_caps_the_command():
  # 1200 + (100 - 300) * 2 = 800
  assert apply_trqi_driver_torque_limits(790, 790, -300) == (790, False)
  assert apply_trqi_driver_torque_limits(810, 800, -300) == (800, True)
  assert apply_trqi_driver_torque_limits(-810, -800, 300) == (-800, True)


def test_above_the_cap_the_command_falls_at_the_panda_rate():
  last, out = 1000, []
  for _ in range(30):
    last, _ = apply_trqi_driver_torque_limits(1000, last, -500)  # cap 400
    out.append(last)
  assert out[:3] == [970, 940, 910]
  assert out[-1] == 400
  assert all(a - b <= P.DRIVER_RATE_DOWN for a, b in zip([1000] + out[:-1], out, strict=True))


def test_unwinding_is_never_held_back():
  assert apply_trqi_driver_torque_limits(0, 1000, -500) == (0, False)
  assert apply_trqi_driver_torque_limits(-6, 0, 0) == (-6, False)


def test_unlimited_command_is_unchanged_and_limited_is_whole_ncm():
  assert apply_trqi_driver_torque_limits(512.6, 506.4, 0) == (512.6, False)
  out, limited = apply_trqi_driver_torque_limits(820.4, 815.7, -300)
  assert limited and out == 800 and isinstance(out, int)
