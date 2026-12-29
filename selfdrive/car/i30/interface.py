from math import fabs

from cereal import car
from panda import Panda
from openpilot.common.numpy_fast import interp
from openpilot.selfdrive.car import create_button_events, get_safety_config
from openpilot.selfdrive.car.interfaces import CarInterfaceBase
from openpilot.selfdrive.car.i30.values import Buttons, CarControllerParams, TRQI_TORQUE_TUNE, TrqiSteerLimitParams, i30_uses_trqi_steering

ButtonType = car.CarState.ButtonEvent.Type
EventName = car.CarEvent.EventName
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}
TRQI_FRICTION_THRESHOLD = 0.6  # m/s^2
TRQI_SETPOINT_FILTER_TAU = 0.05  # s
# Lane changes above 60 km/h: the model asks for ~2 m/s^3 and the car delivers ~3 m/s^3 at the
# counter-steer, where the 6 Ncm/frame slew leaves the wheel stuck and it then snaps through centre
# (2026-11-20/25 drives: real jerk / demand 3.1 vs 2.2 before Nov 18). 2.0 keeps the model's peak and
# costs ~0.14 m median open-loop path deviation; lower values cost much more (1.5: 0.36 m).
TRQI_LANE_CHANGE_MAX_LATERAL_JERK = 2.0  # m/s^3
TRQI_LANE_CHANGE_JERK_MIN_SPEED = 16.67  # m/s, 60 km/h
# The model steers a lane change by feedback (distance to go, minus lateral speed). When it asks for a lot,
# the torque can't follow at 6 Ncm/frame, the car reacts 0.7-0.9 s late and the loop swings: 3 of 41 lane
# changes on 00000687, 68a and 68b swung from side to side. A smaller request stays inside what the steering can
# follow. Closed-loop sim of 38 of them: very harsh ones 29% -> 2%, same time to reach the lane.
TRQI_LANE_CHANGE_CURVATURE_GAIN = 0.75
TRQI_LANE_CHANGE_CURVATURE_GAIN_MIN_SPEED = 22.22  # m/s, 80 km/h; nearly all the data is above 88 km/h


class CarInterface(CarInterfaceBase):
  def get_torque_feedforward_scale(self, v_ego: float) -> float:
    if i30_uses_trqi_steering():
      # The 1.08 boost covered EPS torque shortfalls that TRQI 0.2.9 (above ~67 km/h) and 0.2.10
      # (35/40 km/h rows) fixed in the map. With both, curves overshot (2026-12-01..03 drives).
      return 1.0
    # Breakpoints in m/s correspond to 0, 36, 72, 90, ~100, and 144 km/h.
    return float(interp(v_ego, [0.0, 10.0, 20.0, 25.0, 27.8, 40.0], [1.08, 1.08, 1.08, 1.08, 1.0, 1.0]))

  def get_torque_friction_threshold(self) -> float:
    # With SteerFriction 0.117 (1.4 Nm) this keeps the near-zero-error gain of half that friction at 0.3,
    # adding friction torque only for errors above 0.3 m/s^2 (curve-exit sticking).
    return TRQI_FRICTION_THRESHOLD if i30_uses_trqi_steering() else super().get_torque_friction_threshold()

  def get_torque_setpoint_filter_tau(self) -> float:
    # Smooths the 20 Hz model steps before P and feedforward amplify them.
    return TRQI_SETPOINT_FILTER_TAU if i30_uses_trqi_steering() else super().get_torque_setpoint_filter_tau()

  def get_lane_change_max_lateral_jerk(self, v_ego: float) -> float | None:
    if i30_uses_trqi_steering() and v_ego > TRQI_LANE_CHANGE_JERK_MIN_SPEED:
      return TRQI_LANE_CHANGE_MAX_LATERAL_JERK
    return super().get_lane_change_max_lateral_jerk(v_ego)

  def get_lane_change_curvature_gain(self, v_ego: float) -> float:
    if i30_uses_trqi_steering() and v_ego > TRQI_LANE_CHANGE_CURVATURE_GAIN_MIN_SPEED:
      return TRQI_LANE_CHANGE_CURVATURE_GAIN
    return super().get_lane_change_curvature_gain(v_ego)

  def get_steer_limited_threshold(self) -> float:
    if i30_uses_trqi_steering():
      return TrqiSteerLimitParams.LIMITED_GAP / TrqiSteerLimitParams.STEER_MAX
    return super().get_steer_limited_threshold()

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX

  @staticmethod
  def get_steer_feedforward_sigmoid(desired_angle, v_ego):
    v_ego = min(v_ego, 25)

    desired_angle *= 0.0205
    sigmoid = desired_angle / (1 + fabs(desired_angle))
    return 0.10006696 * sigmoid * (v_ego + 3.12485927)

  def get_steer_feedforward_function(self):
    return self.get_steer_feedforward_sigmoid

  @staticmethod
  def _get_params(ret, candidate, fingerprint, car_fw, experimental_long, docs, frogpilot_toggles):
    ret.carName = "i30"
    safety_param = Panda.FLAG_I30_LONGITUDINAL
    if i30_uses_trqi_steering():
      safety_param |= Panda.FLAG_I30_TRQI
    ret.safetyConfigs = [get_safety_config(car.CarParams.SafetyModel.hyundaiCommunity, safety_param)]
    ret.radarUnavailable = True

    ret.openpilotLongitudinalControl = True
    ret.experimentalLongitudinalAvailable = False
    ret.pcmCruise = False
    ret.dashcamOnly = False

    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.4

    ret.stoppingControl = True
    ret.vEgoStopping = 1.0

    ret.longitudinalTuning.deadzoneBP = [0.]
    ret.longitudinalTuning.deadzoneV = [0.]
    ret.longitudinalTuning.kpV = [0.1]
    ret.longitudinalTuning.kiV = [0.0]
    ret.stopAccel = 0.0
    ret.longitudinalActuatorDelay = 0.2

    ret.enableGasInterceptor = True

    if ret.enableGasInterceptor:
      ret.longitudinalTuning.kpBP = [0., 15., 30.]
      ret.longitudinalTuning.kiBP = [0., 15., 30.]
      ret.longitudinalTuning.kpV = [0.1, 0.2, 0.3]
      ret.longitudinalTuning.kiV = [0.02, 0.025, 0.03]

    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
    if i30_uses_trqi_steering():
      ret.lateralTuning.torque.latAccelFactor = TRQI_TORQUE_TUNE.LAT_ACCEL_FACTOR
      ret.lateralTuning.torque.friction = TRQI_TORQUE_TUNE.FRICTION

    return ret

  def _update(self, c, frogpilot_toggles):
    ret, fp_ret = self.CS.update(self.cp, self.cp_cam, frogpilot_toggles)

    if self.CP.openpilotLongitudinalControl:
      ret.buttonEvents = create_button_events(self.CS.cruise_buttons[-1], self.CS.prev_cruise_buttons, BUTTONS_DICT)

    allow_enable = any(btn in ENABLE_BUTTONS for btn in self.CS.cruise_buttons) or any(self.CS.main_buttons)
    events = self.create_common_events(ret, pcm_enable=self.CS.CP.pcmCruise, allow_enable=allow_enable)

    # Allow engagement with openpilot long control even if stock cruise is not available
    if self.CP.openpilotLongitudinalControl and EventName.wrongCarMode in events.names:
      events.events.remove(EventName.wrongCarMode)

    if ret.clutchPressed:
      events.add(EventName.pedalPressed)

    if self.CS.brake_error:
      events.add(EventName.brakeUnavailable)

    trqi_non_immediate_expired = self.CS.trqi_non_immediate_disengage_error and not self.CS.trqi_non_immediate_disengage_pending
    if self.CS.trqi_immediate_disengage_error or trqi_non_immediate_expired:
      events.add(EventName.trqiDisengageError)
    elif self.CS.trqi_non_immediate_disengage_pending:
      events.add(EventName.trqiNonDisengageError)
    # TRQI refuses steering until about 200 ms after a brake release or a trip. Only block entry:
    # holding the steering command back until the latch clears would resume by itself after a trip.
    # A pressed brake already blocks entry with its own alert.
    if self.CS.trqi_safety_latched and not ret.brakePressed:
      events.add(EventName.trqiNotReady)
    if self.CS.trqi_mcu_temp_high:
      events.add(EventName.trqiMcuTempHigh)
    if self.CS.trqi_limit:
      events.add(EventName.trqiLimit)

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    if self.low_speed_alert:
      events.add(car.CarEvent.EventName.belowSteerSpeed)

    ret.events = events.to_msg()

    return ret, fp_ret
