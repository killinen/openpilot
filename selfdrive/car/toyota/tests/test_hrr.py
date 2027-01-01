from types import SimpleNamespace

from cereal import car, custom
from panda import Panda

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.can.tests.test_packer_parser import can_list_to_can_capnp
from openpilot.selfdrive.car.toyota import toyotacan
from openpilot.selfdrive.car.toyota.carcontroller import CarController
from openpilot.selfdrive.car.toyota.carstate import (CarState, LS600H_HRR_STATUS_MAX_AGE_FRAMES, LS600H_HRR_TEMPERATURE_MAX_AGE_FRAMES,
                                                      LS600H_HRR_WRAP_HOLD_MAX_FRAMES, LS600hAccHold, ls600h_eps_faults,
                                                      ls600h_hrr_ecu_overtemperature,
                                                      ls600h_hrr_steering_valid, ls600h_hrr_wrap_holdover_valid)
from openpilot.selfdrive.car.toyota.values import CAR, DBC, ToyotaFlags


def build_controller():
  CP = car.CarParams.new_message()
  CP.carFingerprint = CAR.LEXUS_LS600h
  CP.carName = "toyota"
  CP.flags = int(ToyotaFlags.UNSUPPORTED_DSU | ToyotaFlags.RAISED_ACCEL_LIMIT)
  CP.lateralTuning.init("torque")
  CP.openpilotLongitudinalControl = False
  return CarController(DBC[CAR.LEXUS_LS600h]["pt"], CP, None)


def build_car_state():
  out = car.CarState.new_message()
  out.gearShifter = car.CarState.GearShifter.park
  return SimpleNamespace(
    out=out,
    pcm_acc_status=0,
    pcm_follow_distance=0,
    acc_type=1,
    gvc=0.0,
    lkas_hud={},
  )


def build_toggles():
  return SimpleNamespace(sng_hack=False, lock_doors=False, unlock_doors=False)


def test_ls600h_params_enable_hrr_steering_with_stock_longitudinal():
  from openpilot.selfdrive.car.toyota.interface import CarInterface

  toggles = SimpleNamespace(disable_openpilot_long=False)
  CP = CarInterface.get_params(CAR.LEXUS_LS600h, {0: {}, 1: {}, 2: {}}, [], False, toggles)

  assert CP.safetyConfigs[0].safetyModel == car.CarParams.SafetyModel.toyota
  assert CP.safetyConfigs[0].safetyParam & Panda.FLAG_TOYOTA_HRR
  assert CP.safetyConfigs[0].safetyParam & Panda.FLAG_TOYOTA_STOCK_LONGITUDINAL
  assert not CP.safetyConfigs[0].safetyParam & Panda.FLAG_TOYOTA_ALT_BRAKE
  assert CP.pcmCruise
  assert not CP.openpilotLongitudinalControl


def test_ls600h_hrr_true_angle_status_requirements():
  status = {
    "True_Angle_Valid": 1,
    "True_Angle_Initialized": 1,
    "True_Angle_Resolver_Valid": 1,
    "True_Angle_Calibrated": 1,
    "True_Angle_Wrap_Ambiguous": 0,
  }
  assert ls600h_hrr_steering_valid(status, LS600H_HRR_STATUS_MAX_AGE_FRAMES)

  for signal in ("True_Angle_Valid", "True_Angle_Initialized",
                 "True_Angle_Resolver_Valid", "True_Angle_Calibrated"):
    invalid_status = status | {signal: 0}
    assert not ls600h_hrr_steering_valid(invalid_status, 0)

  assert not ls600h_hrr_steering_valid(status | {"True_Angle_Wrap_Ambiguous": 1}, 0)
  assert not ls600h_hrr_steering_valid(status, LS600H_HRR_STATUS_MAX_AGE_FRAMES + 1)


def test_ls600h_hrr_true_angle_dbc_layout():
  parser = CANParser(DBC[CAR.LEXUS_LS600h]["pt"], [
    ("HRR_TrueAngleStatus", 0),
    ("HRR_PerformanceStatus", 0),
  ], 0)
  packer = CANPacker(DBC[CAR.LEXUS_LS600h]["pt"])
  msg = packer.make_can_msg("HRR_TrueAngleStatus", 0, {
    "True_Steering_Angle": -3.08,
    "DLY_Samples": 42,
  })
  parser.update_strings([can_list_to_can_capnp([msg])])

  assert parser.vl["HRR_TrueAngleStatus"]["True_Steering_Angle"] == -3.08
  assert parser.vl["HRR_TrueAngleStatus"]["DLY_Samples"] == 42


def test_ls600h_eps_faults_from_recorded_frames():
  # Byte 0 values recorded during the July 2026 EPS faults (routes 00000010-00000014).
  parser = CANParser(DBC[CAR.LEXUS_LS600h]["pt"], [("STEER_TORQUE_SENSOR", 0)], 0)
  cases = {
    "8800050000fffef4": (False, False),  # normal
    "8a0000000002655b": (False, False),  # torque data invalid only (pending)
    "9800a2000000cf73": (True, False),   # intermittent: assist suspended, can clear
    "9a00000000ff0104": (True, False),
    "9e00000000000008": (False, True),   # latched until the ignition cycle
    "0e00000000000078": (False, False),  # key-off, not a fault
  }
  for frame, expected in cases.items():
    parser.update_strings([can_list_to_can_capnp([[0x260, 0, bytes.fromhex(frame), 0]])])
    assert ls600h_eps_faults(parser.vl["STEER_TORQUE_SENSOR"]) == expected, frame


def test_ls600h_gear_from_recorded_frames():
  CP = car.CarParams.new_message()
  CP.carFingerprint = CAR.LEXUS_LS600h
  CP.wheelSpeedFactor = 1.0
  FPCP = custom.FrogPilotCarParams.new_message()
  state = CarState(CP, FPCP)
  pt, body = CarState.get_can_parser(CP, FPCP), CarState.get_cam_can_parser(CP, FPCP)

  def gear(frame):
    body.update_strings([can_list_to_can_capnp([[0x120, 0, bytes.fromhex(frame), 1]])])
    return str(state.update_ls600h(pt, body, None)[0].gearShifter)

  # Recorded in December 2026 drives with known driving direction and door state.
  assert gear("0000009020754d") == "park"
  assert gear("0000009021754e") == "reverse"
  assert gear("0000009022754f") == "neutral"
  assert gear("00000090237550") == "drive"
  assert gear("0000009021754f") == "drive"  # bad checksum, frame ignored
  assert gear("00000090247551") == "sport"
  assert gear("00000090257552") == "unknown"  # valid checksum, gear never seen


def test_ls600h_acc_hold():
  FOLLOWING, HOLDING, RELEASED = 4, 5, 6
  acc = LS600hAccHold()

  def run(acc_state, distance, rel_speed, frames=100):
    for _ in range(frames):
      acc.update(acc_state, distance, rel_speed)
    return acc.lead_left

  assert not run(FOLLOWING, 4, 0)
  assert not run(FOLLOWING, 9, 2)
  assert not run(HOLDING, 4, 0)
  assert not run(HOLDING, 5, 1)  # a standing lead flickers by 1 m
  assert not run(HOLDING, 255, 2)  # no lead
  assert not run(HOLDING, 6, 1, frames=LS600hAccHold.MIN_FRAMES - 1)
  assert run(HOLDING, 6, 1, frames=1)
  assert run(HOLDING, 255, 0)  # stays until the release
  assert not acc.released
  assert not run(RELEASED, 9, 2)
  assert acc.released
  assert not run(HOLDING, 9, 2)  # the next stop starts over
  assert not acc.released


def test_ls600h_hrr_wrap_holdover_requirements():
  wrap_ambiguous = {
    "True_Angle_Resolver_Valid": 1,
    "True_Angle_Calibrated": 1,
    "True_Angle_Wrap_Ambiguous": 1,
  }
  assert ls600h_hrr_wrap_holdover_valid(wrap_ambiguous, 0, LS600H_HRR_WRAP_HOLD_MAX_FRAMES)
  assert not ls600h_hrr_wrap_holdover_valid(wrap_ambiguous, 1, 1)
  assert not ls600h_hrr_wrap_holdover_valid(wrap_ambiguous, 0, LS600H_HRR_WRAP_HOLD_MAX_FRAMES + 1)
  assert not ls600h_hrr_wrap_holdover_valid(wrap_ambiguous | {"True_Angle_Resolver_Valid": 0}, 0, 1)
  assert not ls600h_hrr_wrap_holdover_valid(wrap_ambiguous | {"True_Angle_Calibrated": 0}, 0, 1)
  assert not ls600h_hrr_wrap_holdover_valid(wrap_ambiguous | {"True_Angle_Wrap_Ambiguous": 0}, 0, 1)


def test_ls600h_hrr_ecu_high_temperature_warning_requirements():
  status = {"MCU_Temperature": 86, "MCU_Temperature_Valid": 1}
  assert ls600h_hrr_ecu_overtemperature(status, LS600H_HRR_TEMPERATURE_MAX_AGE_FRAMES)
  assert not ls600h_hrr_ecu_overtemperature(status | {"MCU_Temperature": 85}, 0)
  assert not ls600h_hrr_ecu_overtemperature(status | {"MCU_Temperature_Valid": 0}, 0)
  assert not ls600h_hrr_ecu_overtemperature(status, LS600H_HRR_TEMPERATURE_MAX_AGE_FRAMES + 1)


def test_ls600h_controller_sends_hrr_torque():
  controller = build_controller()
  CS = build_car_state()
  toggles = build_toggles()

  inactive = car.CarControl.new_message()
  _, sends = controller.update(inactive.as_reader(), CS, 0, toggles)
  assert len(sends) == 1
  assert sends[0][0] == 0x160
  assert sends[0][3] == 2
  assert sends[0][2][4] & 0x3 == 0

  active = car.CarControl.new_message()
  active.enabled = True
  active.latActive = True
  active.actuators.steer = 0.5
  actuators, sends = controller.update(active.as_reader(), CS, 0, toggles)

  assert len(sends) == 1
  address, _, payload, bus = sends[0]
  assert address == 0x160
  assert bus == 2
  assert len(payload) == 7
  assert payload[4] & 0x3 == 0x3

  torque_raw = payload[0] | ((payload[1] & 0xF) << 8)
  assert torque_raw == 8  # existing 8.2 Ncm/frame windup limit, rounded for CAN
  assert actuators.steerOutputCan == 8


def test_ls600h_hrr_torque_command_clamps_to_scaled_range():
  assert toyotacan.clamp_hrr_torque_demand(801) == 800
  assert toyotacan.clamp_hrr_torque_demand(-801) == -800


def hrr_torque(sends):
  payload = next(s[2] for s in sends if s[0] == 0x160)
  raw = payload[0] | ((payload[1] & 0xF) << 8)
  return raw - 0x1000 if raw & 0x800 else raw


def test_ls600h_engagement_starts_from_driver_torque():
  toggles = build_toggles()
  inactive = car.CarControl.new_message().as_reader()

  def first_torques(steer, column_torque, frames=1):
    controller, CS = build_controller(), build_car_state()
    CS.out.steeringTorque = column_torque
    active = car.CarControl.new_message()
    active.latActive = True
    active.actuators.steer = steer
    _, sends = controller.update(inactive, CS, 0, toggles)
    assert hrr_torque(sends) == 0
    return [hrr_torque(controller.update(active.as_reader(), CS, 0, toggles)[1]) for _ in range(frames)]

  # Driver holds half of the full torque (157 of 314 units = 400 Ncm); the ramp continues from there
  assert first_torques(0.75, 157) == [408]
  assert first_torques(-0.75, -157) == [-408]
  # Never above the request
  assert first_torques(0.25, 157, frames=3) == [200, 200, 200]
  # Opposite direction, or no torque reading: ramp from zero as before
  assert first_torques(0.5, -157) == [8]
  assert first_torques(0.5, 0) == [8]


def test_ls600h_column_torque_only_used_when_engaging():
  controller, CS, toggles = build_controller(), build_car_state(), build_toggles()
  active = car.CarControl.new_message()
  active.latActive = True
  active.actuators.steer = 0.5
  active = active.as_reader()
  assert hrr_torque(controller.update(active, CS, 0, toggles)[1]) == 8

  CS.out.steeringTorque = 157
  assert hrr_torque(controller.update(active, CS, 0, toggles)[1]) == 16
  controller.update(car.CarControl.new_message().as_reader(), CS, 0, toggles)
  assert hrr_torque(controller.update(active, CS, 0, toggles)[1]) == 400
