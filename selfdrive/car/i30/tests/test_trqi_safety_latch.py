"""TRQI 0.2.11 refuses steering while its safety latch is set, so openpilot must not engage then."""
from collections import defaultdict
from types import SimpleNamespace

import pytest
from cereal import car
from opendbc.can.parser import CANParser

from openpilot.selfdrive.car import make_can_msg
from openpilot.selfdrive.car.i30 import carstate
from openpilot.selfdrive.car.i30.i30can import compute_trqi_crc8
from openpilot.selfdrive.car.i30.interface import CarInterface
from openpilot.selfdrive.car.i30.values import CAR, DBC
from openpilot.selfdrive.controls.lib.events import ET, EVENTS, Events
from openpilot.selfdrive.pandad import can_list_to_can_capnp

EventName = car.CarEvent.EventName


def safety_status(byte5):
  payload = bytes([0x05, 10, 10, 0, 25, byte5, 1])
  return payload + bytes([compute_trqi_crc8(0x246, payload)])


@pytest.mark.parametrize("byte5,latched,refused,cause", [
  (0x00, 0, 0, 0),
  (0x03, 0, 0, 0),   # all that 0.2.10 can send
  (0x14, 1, 0, 1),   # startup
  (0x7C, 1, 1, 7),   # active command refused after a brake trip
  (0xA4, 1, 0, 10),  # DAC lockout
])
def test_dbc_decodes_latch(byte5, latched, refused, cause):
  parser = CANParser(DBC[CAR.HYUNDAI_I30_GD_2014]["pt"], [("TRQI_SafetyStatus", 0)], 1)
  parser.update_strings([can_list_to_can_capnp([make_can_msg(0x246, safety_status(byte5), 1)])])
  vl = parser.vl["TRQI_SafetyStatus"]
  assert (vl["Safety_Latched"], vl["Active_Command_Refused"], vl["Safety_Latch_Cause"]) == (latched, refused, cause)


def fake_parser(**messages):
  vl = defaultdict(lambda: defaultdict(float))
  for name, signals in messages.items():
    vl[name].update(signals)
  return SimpleNamespace(vl=vl, vl_all=defaultdict(lambda: defaultdict(list)),
                         ts_nanos=defaultdict(lambda: defaultdict(int)), can_valid=True)


@pytest.mark.parametrize("trqi,latched,brake,blocked", [
  (True, 1, 1, True),
  (True, 0, 1, False),
  (True, 1, 2, False),  # the brake has its own no-entry alert
  (False, 1, 1, False),
])
def test_latch_blocks_entry(monkeypatch, trqi, latched, brake, blocked):
  monkeypatch.setattr(carstate, "i30_uses_trqi_steering", lambda: trqi)
  CP = car.CarParams.new_message(carName="i30", carFingerprint=CAR.HYUNDAI_I30_GD_2014, openpilotLongitudinalControl=True)
  state = carstate.CarState(CP, None)
  cp = fake_parser(EMS_DCT2={"BRAKE_ACT": brake}, EMS2={"BRAKE_ACT": brake})
  cam = fake_parser(TRQI_SafetyStatus={"Safety_Latched": latched})

  CI = CarInterface.__new__(CarInterface)
  CI.__dict__.update(CP=CP, CS=state, cp=cp, cp_cam=cam, low_speed_alert=False)
  monkeypatch.setattr(CI, "create_common_events", lambda *args, **kwargs: Events(), raising=False)
  ret, _ = CI._update(None, None)
  names = [e.name for e in ret.events]
  assert (EventName.trqiNotReady in names) == blocked
  assert EventName.trqiDisengageError not in names


def test_not_ready_only_blocks_entry():
  assert set(EVENTS[EventName.trqiNotReady]) == {ET.NO_ENTRY}
