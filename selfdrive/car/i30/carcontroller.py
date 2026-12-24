import math

from openpilot.common.numpy_fast import clip, interp
from opendbc.can.packer import CANPacker
from openpilot.selfdrive.car import apply_driver_steer_torque_limits
from openpilot.selfdrive.car.i30 import i30can
from openpilot.selfdrive.car.i30.values import I30_LEGACY_PEDAL_ACCEL, I30_PEDAL_MAP_ENABLED, CarControllerParams, SteerLimitParams, TrqiSteerLimitParams, i30_uses_trqi_steering
from openpilot.selfdrive.car.interfaces import CarControllerBase

SAMPLING_FREQ = 100  # Hz

# Steering request low-pass tuning. These are kept separate so the legacy SSC
# path and the TRQI path can be tuned independently without changing behavior in
# the other backend.
TRQI_ALPHA = 1.0
SSC_ALPHA = 0.35
TRQI_OUT_TQ_LIMIT_THRESHOLD = TrqiSteerLimitParams.MAX_STEERING_TQ / 100.0

# Steer angle limits
ANGLE_MAX_BP = [5., 15., 30]  # m/s (8, 54, 108 km/h)
ANGLE_MAX = [200., 30., 15.]  # deg
ANGLE_RATE_BP = [0., 5., 15.]
ANGLE_RATE_WINDUP = [500., 80., 15.]  # deg/s windup rate limit
ANGLE_RATE_UNWIND = [500., 350., 40.]  # deg/s unwind rate limit

# Simple exponential smoothing
def lowpass_filter(new_val, prev_val, alpha):
  return alpha * new_val + (1 - alpha) * prev_val


def apply_trqi_driver_torque_limits(apply_tq, last_tq, driver_tq):
  """Mirror of Panda's driver_limit_check for 0x232, in whole Ncm.

  Torque toward the side the driver opposes is capped in proportion to the driver's
  effort. Above the cap the command falls DRIVER_RATE_DOWN per frame, no faster than
  Panda requires, so the firmware step check is not tripped either. Panda sees the
  rounded values the host sends, so the check uses those. An unlimited command is
  returned unchanged."""
  P = TrqiSteerLimitParams
  max_tq = int(P.MAX_STEERING_TQ)
  sent_tq = int(round(apply_tq))
  last_tq = int(round(last_tq))
  driver_max = max(min(max_tq, max_tq + (P.DRIVER_ALLOWANCE + driver_tq) * P.DRIVER_FACTOR), 0)
  driver_min = min(max(-max_tq, -max_tq + (-P.DRIVER_ALLOWANCE + driver_tq) * P.DRIVER_FACTOR), 0)
  upper = max(last_tq - P.DRIVER_RATE_DOWN, driver_max)
  lower = min(last_tq + P.DRIVER_RATE_DOWN, driver_min)
  if lower <= sent_tq <= upper:
    return apply_tq, False
  return int(clip(sent_tq, lower, upper)), True


# Shared first-order rate limiter used by both steering backends.
def apply_rate_limited_steering_limits(apply_torque, apply_torque_last, LIMITS):
  if apply_torque_last > 0:
    apply_torque = clip(apply_torque,
                        max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
                        apply_torque_last + LIMITS.STEER_DELTA_UP)
  else:
    apply_torque = clip(apply_torque,
                        apply_torque_last - LIMITS.STEER_DELTA_UP,
                        min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP))

  apply_torque = clip(apply_torque, -LIMITS.MAX_STEERING_TQ, LIMITS.MAX_STEERING_TQ)

  return apply_torque


def apply_rate_limited_steering_limits_with_flags(apply_torque, apply_torque_last, LIMITS, delta_up=None, delta_down=None):
  delta_up = LIMITS.STEER_DELTA_UP if delta_up is None else delta_up
  delta_down = LIMITS.STEER_DELTA_DOWN if delta_down is None else delta_down
  delta_up_limited = False
  delta_down_limited = False
  max_limited = False

  if apply_torque_last > 0:
    lower_down = apply_torque_last - delta_down
    lower_up_floor = -delta_up
    lower = max(lower_down, lower_up_floor)
    upper = apply_torque_last + delta_up
    if apply_torque < lower:
      delta_down_limited = lower == lower_down
      delta_up_limited = lower == lower_up_floor
    elif apply_torque > upper:
      delta_up_limited = True
  else:
    lower = apply_torque_last - delta_up
    upper_down = apply_torque_last + delta_down
    upper_up_cap = delta_up
    upper = min(upper_down, upper_up_cap)
    if apply_torque < lower:
      delta_up_limited = True
    elif apply_torque > upper:
      delta_down_limited = upper == upper_down
      delta_up_limited = upper == upper_up_cap

  rate_limited = clip(apply_torque, lower, upper)
  max_clipped = clip(rate_limited, -LIMITS.MAX_STEERING_TQ, LIMITS.MAX_STEERING_TQ)
  max_limited = abs(rate_limited - max_clipped) > 1e-6

  return max_clipped, delta_up_limited, delta_down_limited, max_limited


class CarController(CarControllerBase):
  def __init__(self, dbc_name, CP, VM):
    self.CP = CP
    self.VM = VM
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_name)
    self.frame = 0

    self.use_trqi_steering = i30_uses_trqi_steering()
    # Publish the same startup selection used below, rather than the current
    # toggle value (which may change before the next controller restart).
    self.CP.steeringMode = "trqi_tq_delta" if self.use_trqi_steering else "legacy_ssc"

    self.apply_steer_last = 0
    self.steer_rate_limited = False
    self.accel = 0
    self.gas = 0

    # StepperServo variables, redundant safety check with the board
    self.last_target_angle_lim = 0
    self.last_fault_frame = -200
    self.target_angle_delta = 0
    self.last_steer_tq = 0

    # TRQI mode keeps its own command state because the command domain is the
    # sender's synthetic TQ scale, not the old SSC Nm signal.
    self.last_trqi_tq = 0.0
    self.trqi_counter = 0
    # Catch-up slew gating (see TrqiSteerLimitParams.CATCHUP_*).
    self.trqi_lat_active_frames = 0
    self.trqi_driver_holdoff = 0  # pressed / passthrough requested / pending flags
    self.trqi_analog_holdoff = 0  # analog SNR difference only
    self.trqi_pending_frames = 0  # consecutive frames, see CATCHUP_DRIVER_CONFIRM_FRAMES
    self.trqi_analog_frames = 0
    self.trqi_lane_change_holdoff = 0
    self.trqi_lane_change_gated = False
    self.trqi_catchup_active = False
    # Near-zero slow slew in curves (see TrqiSteerLimitParams.NEAR_ZERO_*).
    self.trqi_setpoint_lp = 0.0
    self.trqi_near_zero_active = False

  def update_trqi_setpoint(self, lat_active, curvature, v_ego):
    lat_accel = curvature * v_ego ** 2
    if not lat_active:
      self.trqi_setpoint_lp = lat_accel
      return
    k = (1.0 / SAMPLING_FREQ) / (TrqiSteerLimitParams.NEAR_ZERO_SETPOINT_TAU + 1.0 / SAMPLING_FREQ)
    self.trqi_setpoint_lp += k * (lat_accel - self.trqi_setpoint_lp)

  def trqi_near_zero_allowed(self):
    if self.trqi_lat_active_frames < TrqiSteerLimitParams.CATCHUP_ENGAGE_FRAMES:
      return False
    if self.trqi_lane_change_holdoff > 0 or self.trqi_driver_holdoff > 0 or self.trqi_analog_holdoff > 0:
      return False
    return abs(self.last_trqi_tq) < TrqiSteerLimitParams.NEAR_ZERO_ZONE and \
      abs(self.trqi_setpoint_lp) > TrqiSteerLimitParams.NEAR_ZERO_MIN_LAT_ACCEL

  def update_trqi_catchup_gate(self, lat_active, CS, lane_change=False):
    self.trqi_lat_active_frames = min(self.trqi_lat_active_frames + 1, TrqiSteerLimitParams.CATCHUP_ENGAGE_FRAMES) if lat_active else 0

    # Driver on the wheel: firmware passthrough active (steeringPressed), requested or
    # confirming. The analog SNR difference above the host threshold is tracked separately,
    # because it also rises with EPS load (see CATCHUP_ANALOG_UNWIND_MAX_SPEED). The two
    # unconfirmed signals must last, because a jumping wheel trips them for a few frames.
    confirm = TrqiSteerLimitParams.CATCHUP_DRIVER_CONFIRM_FRAMES
    pending = bool(getattr(CS, "trqi_snr_passthrough_pending", False))
    analog = getattr(CS, "trqi_snr_diff_mv", 0.0) >= TrqiSteerLimitParams.CATCHUP_DRIVER_MV
    self.trqi_pending_frames = min(self.trqi_pending_frames + 1, confirm) if pending else 0
    self.trqi_analog_frames = min(self.trqi_analog_frames + 1, confirm) if analog else 0
    driver_flags = bool(CS.out.steeringPressed) or \
      bool(getattr(CS, "trqi_snr_passthrough_requested", False)) or \
      self.trqi_pending_frames >= confirm
    driver_analog = self.trqi_analog_frames >= confirm
    if driver_flags:
      self.trqi_driver_holdoff = TrqiSteerLimitParams.CATCHUP_HOLDOFF_FRAMES
    elif self.trqi_driver_holdoff > 0:
      self.trqi_driver_holdoff -= 1
    if driver_analog:
      self.trqi_analog_holdoff = TrqiSteerLimitParams.CATCHUP_HOLDOFF_FRAMES
    elif self.trqi_analog_holdoff > 0:
      self.trqi_analog_holdoff -= 1

    # Lane changes keep the nominal slew. `lane_change` is the model lane-change state (CC
    # blinkers), which can outlast the physical blinker. The speed condition latches for the
    # episode so crossing 50 km/h never switches policy mid-manoeuvre.
    if CS.out.leftBlinker or CS.out.rightBlinker or lane_change:
      self.trqi_lane_change_holdoff = TrqiSteerLimitParams.CATCHUP_LANE_CHANGE_HOLDOFF_FRAMES
    elif self.trqi_lane_change_holdoff > 0:
      self.trqi_lane_change_holdoff -= 1
    if self.trqi_lane_change_holdoff == 0:
      self.trqi_lane_change_gated = False
    elif CS.out.vEgo > TrqiSteerLimitParams.CATCHUP_LANE_CHANGE_MIN_SPEED:
      self.trqi_lane_change_gated = True

  def trqi_catchup_allowed(self, v_ego, windup):
    if self.trqi_lat_active_frames < TrqiSteerLimitParams.CATCHUP_ENGAGE_FRAMES or self.trqi_lane_change_gated:
      return False
    if self.trqi_driver_holdoff > 0:
      return False
    if self.trqi_analog_holdoff > 0:
      # Unwinding toward zero only removes openpilot torque; allow it on an analog-only
      # indication at low speed, never for windup.
      return not windup and v_ego <= TrqiSteerLimitParams.CATCHUP_ANALOG_UNWIND_MAX_SPEED
    return True

  def update(self, CC, CS, now_nanos, frogpilot_toggles):
    actuators = CC.actuators
    can_sends = []

    if self.use_trqi_steering:
      # TRQI torque mode only needs the torque-like path. The old standalone angle
      # request does not exist on the TRQI bus, so we translate openpilot steer
      # directly into signed EPS output-torque Ncm demand for 0x232.
      self.target_angle_delta = 0.0
      self.apply_steer_last = 0
      self.last_target_angle_lim = 0.0
      self.last_steer_tq = 0.0

      trqi_limit_flags = 0
      self.update_trqi_catchup_gate(CC.latActive, CS, CC.leftBlinker or CC.rightBlinker)
      self.update_trqi_setpoint(CC.latActive, actuators.curvature, CS.out.vEgo)
      if CC.latActive:
        requested_trqi_tq = actuators.steer * TrqiSteerLimitParams.STEER_MAX

        # Filter the output so the raw Ncm request does not chatter on the board.
        # Higher alpha follows the requested steering faster with less smoothing.
        # Lower alpha smooths more, but it also makes steering response slower.
        alpha = TRQI_ALPHA
        filtered_trqi_tq = lowpass_filter(requested_trqi_tq, self.last_trqi_tq, alpha)

        lag = abs(filtered_trqi_tq - self.last_trqi_tq)
        gap = lag > TrqiSteerLimitParams.CATCHUP_GAP
        curve_exit = lag > TrqiSteerLimitParams.CATCHUP_UNWIND_GAP and \
          abs(self.last_trqi_tq) > TrqiSteerLimitParams.CATCHUP_UNWIND_MIN_TQ and \
          abs(self.trqi_setpoint_lp) > TrqiSteerLimitParams.CATCHUP_UNWIND_MIN_LAT_ACCEL
        delta_up = delta_down = None
        # delta_down only applies toward zero, so curve_exit never speeds up a windup.
        if (gap or curve_exit) and self.trqi_catchup_allowed(CS.out.vEgo, windup=False):
          delta_down = TrqiSteerLimitParams.CATCHUP_DELTA
        if gap and self.trqi_catchup_allowed(CS.out.vEgo, windup=True):
          delta_up = interp(CS.out.vEgo, TrqiSteerLimitParams.CATCHUP_WINDUP_FADE_BP,
                            [TrqiSteerLimitParams.CATCHUP_DELTA, TrqiSteerLimitParams.STEER_DELTA_UP])
        # Catch-up keeps priority; otherwise slow both directions near zero in curves.
        self.trqi_near_zero_active = self.trqi_near_zero_allowed()
        if self.trqi_near_zero_active:
          delta_up = TrqiSteerLimitParams.NEAR_ZERO_DELTA if delta_up is None else delta_up
          delta_down = TrqiSteerLimitParams.NEAR_ZERO_DELTA if delta_down is None else delta_down
        apply_trqi_tq, delta_up_limited, delta_down_limited, max_limited = apply_rate_limited_steering_limits_with_flags(
          filtered_trqi_tq, self.last_trqi_tq, TrqiSteerLimitParams, delta_up, delta_down
        )

        measured_out_tq = abs(getattr(CS, "steering_torque_out", 0.0))
        if measured_out_tq > TRQI_OUT_TQ_LIMIT_THRESHOLD:
          trqi_limit_flags |= i30can.TRQI_LIMIT_FLAG_OUT_TQ_LIMITED

          # Once the measured MDPS output torque is already above the target
          # window, block only further windup. Still allow the controller to
          # unwind toward zero so the measured output torque can fall again. A step
          # that would cross zero stops at zero: the unwind completes, and windup on
          # the opposite side waits until the guard clears.
          if self.last_trqi_tq != 0.0 and apply_trqi_tq * self.last_trqi_tq < 0.0:
            max_limited = True
            apply_trqi_tq = 0.0
          elif abs(apply_trqi_tq) > abs(self.last_trqi_tq):
            max_limited |= abs(apply_trqi_tq - self.last_trqi_tq) > 1e-6
            apply_trqi_tq = self.last_trqi_tq

        # Panda enforces the same driver limit, in whole Ncm, so this runs last.
        apply_trqi_tq, driver_limited = apply_trqi_driver_torque_limits(
          apply_trqi_tq, self.last_trqi_tq, getattr(CS, "trqi_driver_torque_ncm", 0))
        max_limited |= driver_limited

        # True only when the applied step actually exceeded the nominal slew.
        self.trqi_catchup_active = abs(apply_trqi_tq - self.last_trqi_tq) > TrqiSteerLimitParams.STEER_DELTA_UP + 1e-6

        if delta_up_limited:
          trqi_limit_flags |= i30can.TRQI_LIMIT_FLAG_STEER_DELTA_UP
        if delta_down_limited:
          trqi_limit_flags |= i30can.TRQI_LIMIT_FLAG_STEER_DELTA_DOWN
        if max_limited:
          trqi_limit_flags |= i30can.TRQI_LIMIT_FLAG_STEER_MAX

        self.steer_rate_limited = delta_up_limited or delta_down_limited or max_limited or (abs(filtered_trqi_tq - apply_trqi_tq) > 1e-6)
      else:
        apply_trqi_tq = 0.0
        self.steer_rate_limited = False
        self.trqi_catchup_active = False
        self.trqi_near_zero_active = False

      self.last_trqi_tq = apply_trqi_tq
      can_sends.append(i30can.create_trqi_torque_command(apply_trqi_tq, CC.latActive, self.trqi_counter, trqi_limit_flags))
      self.trqi_counter = (self.trqi_counter + 1) & 0x0F

      # Report the applied command back in openpilot's native steer sign so the
      # rest of the stack still sees the familiar normalized actuator value.
      applied_steer = 0.0
      applied_steering_angle = 0.0
      if TrqiSteerLimitParams.STEER_MAX != 0:
        applied_steer = apply_trqi_tq / TrqiSteerLimitParams.STEER_MAX
    else:
      self.last_trqi_tq = 0.0

      steer = actuators.steer
      new_steer = int(round(steer * self.params.STEER_MAX))
      apply_steer = apply_driver_steer_torque_limits(new_steer, self.apply_steer_last, CS.out.steeringTorque, self.params)
      self.steer_rate_limited = new_steer != apply_steer

      if not CC.latActive:
        apply_steer = 0

      self.apply_steer_last = apply_steer

      # latActive is when OP latControl is ON
      if not CC.latActive:
        apply_steer_req = 0
      else:
        apply_steer_req = 1

      # Cut steering for 2s after fault
      steer_tq = 0
      angle_lim = interp(CS.out.vEgo, ANGLE_MAX_BP, ANGLE_MAX)
      target_angle = actuators.steeringAngleDeg
      if target_angle == 0.0 and actuators.curvature != 0.0:
        # LatControlTorque outputs 0 angle; derive desired angle from curvature for SSC.
        target_angle = math.degrees(self.VM.get_steer_from_curvature(-actuators.curvature, CS.out.vEgo, 0.0))
      target_angle_lim = clip(target_angle, -angle_lim, angle_lim)
      applied_steering_angle = target_angle_lim
      if CC.enabled:
        # windup slower
        if (self.last_target_angle_lim * target_angle_lim) > 0. and abs(target_angle_lim) > abs(self.last_target_angle_lim):
          angle_rate_max = interp(CS.out.vEgo, ANGLE_RATE_BP, ANGLE_RATE_WINDUP)
        else:
          angle_rate_max = interp(CS.out.vEgo, ANGLE_RATE_BP, ANGLE_RATE_UNWIND)
        target_angle_lim = clip(target_angle_lim, self.last_target_angle_lim - angle_rate_max, self.last_target_angle_lim + angle_rate_max)
        self.target_angle_delta = target_angle_lim - CS.out.steeringAngleDeg
        angle_step_max = angle_rate_max / SAMPLING_FREQ  # max angle step per single sample
        angle_step = clip(self.target_angle_delta, -angle_step_max, angle_step_max)  # apply angle step
        self.steer_rate_limited = self.target_angle_delta != angle_step

        raw_steer_tq = actuators.steer * SteerLimitParams.STEER_MAX

        # Filter the output to reduce actuator jitter.
        # Higher alpha follows the requested steering faster with less smoothing.
        # Lower alpha smooths more, but it also makes steering response slower.
        alpha = SSC_ALPHA

        # First order low pass filter
        raw_steer_tq = lowpass_filter(raw_steer_tq, self.last_steer_tq, alpha)

        # Apply steering torque derivative limits
        steer_tq = apply_rate_limited_steering_limits(raw_steer_tq, self.last_steer_tq, SteerLimitParams)

        self.last_steer_tq = steer_tq
      else:
        self.last_steer_tq = 0.0
        self.target_angle_delta = 0.0

      # Send SSC steering command on platforms that expect the standalone steering message.
      can_sends.append(i30can.create_steer_command(self.packer, apply_steer_req, self.target_angle_delta, steer_tq, self.frame))
      applied_steer = apply_steer / self.params.STEER_MAX

    # Longitudinal + gas interceptor (bus 1)
    self.accel = 0.0
    if self.CP.openpilotLongitudinalControl:
      self.accel = clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX) if CC.longActive else 0.0

    if self.CP.openpilotLongitudinalControl and self.CP.enableGasInterceptor:
      if CC.longActive:
        if I30_PEDAL_MAP_ENABLED and frogpilot_toggles.old_long_api and math.isfinite(actuators.gas):
          # Pedal already mapped by longcontrol (fitted map or its explicit legacy fallback).
          pedal_command = actuators.gas
        else:
          pedal_command = interp(self.accel, [0.0, I30_LEGACY_PEDAL_ACCEL], [0.0, 1.0])
        interceptor_gas_cmd = clip(pedal_command, 0.0, 1.0)
      else:
        interceptor_gas_cmd = 0.0

      # Send exactly zero when disabled; this prevents unexpected pedal range rescaling in the interceptor.
      if self.frame % 2 == 0:
        can_sends.append(i30can.create_gas_interceptor_command(self.packer, interceptor_gas_cmd, self.frame // 2))
      self.gas = interceptor_gas_cmd
    else:
      self.gas = 0.0

    new_actuators = actuators.as_builder()
    new_actuators.steer = applied_steer
    new_actuators.steeringAngleDeg = applied_steering_angle
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends
