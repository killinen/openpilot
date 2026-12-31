#!/usr/bin/env python3
from openpilot.common.conversions import Conversions as CV
from openpilot.common.realtime import DT_MDL

from openpilot.frogpilot.common.frogpilot_variables import CRUISING_SPEED, PLANNER_TIME
from openpilot.frogpilot.controls.lib.curve_speed_controller import CurveSpeedController
from openpilot.frogpilot.controls.lib.speed_limit_controller import SpeedLimitController

class FrogPilotVCruise:
  def __init__(self, FrogPilotPlanner):
    self.frogpilot_planner = FrogPilotPlanner

    self.csc = CurveSpeedController(self)
    self.slc = SpeedLimitController()

    self.forcing_stop = False
    self.override_force_stop = False

    self.override_force_stop_timer = 0

    self.slc_approach_distance = -1.
    self.slc_approach_speed = 0.
    self.set_speed = 0

  def update(self, gps_position, now, time_validated, v_cruise, v_ego, sm, frogpilot_toggles):
    force_stop = self.frogpilot_planner.cem.stop_light_detected and sm["controlsState"].enabled and frogpilot_toggles.force_stops
    force_stop &= self.frogpilot_planner.model_stopped
    force_stop &= self.override_force_stop_timer <= 0

    self.force_stop_timer = self.force_stop_timer + DT_MDL if force_stop else 0

    force_stop_enabled = self.force_stop_timer >= 1

    self.override_force_stop |= sm["carState"].gasPressed
    self.override_force_stop |= sm["frogpilotCarState"].accelPressed
    self.override_force_stop &= force_stop_enabled

    if self.override_force_stop:
      self.override_force_stop_timer = 10
    elif self.override_force_stop_timer > 0:
      self.override_force_stop_timer -= DT_MDL

    v_cruise_cluster = max(sm["controlsState"].vCruiseCluster * CV.KPH_TO_MS, v_cruise)
    v_cruise_diff = v_cruise_cluster - v_cruise

    v_ego_cluster = max(sm["carState"].vEgoCluster, v_ego)
    v_ego_diff = v_ego_cluster - v_ego

    # Pfeiferj's Speed Limit Controller
    self.slc.frogpilot_toggles = frogpilot_toggles

    if frogpilot_toggles.speed_limit_controller:
      self.slc.update_limits(sm["frogpilotCarState"].dashboardSpeedLimit, gps_position, sm["frogpilotNavigation"].navigationSpeedLimit, now, time_validated, v_cruise, v_ego, sm,
                             v_ego_diff, self.frogpilot_planner.frogpilot_acceleration.min_accel)
      self.slc.update_override(v_cruise, v_cruise_diff, v_ego, v_ego_diff, sm)

      self.slc_offset = self.slc.offset
      self.slc_target = self.slc.target
    elif frogpilot_toggles.show_speed_limits:
      self.slc.update_limits(sm["frogpilotCarState"].dashboardSpeedLimit, gps_position, sm["frogpilotNavigation"].navigationSpeedLimit, now, time_validated, v_cruise, v_ego, sm)

      self.slc_offset = 0
      self.slc_target = self.slc.target
    else:
      self.slc_offset = 0
      self.slc_target = 0

    # What the car would drive without a curve.
    self.slc_approach_speed = 0.
    self.set_speed = v_cruise
    if frogpilot_toggles.speed_limit_controller:
      slc_speed = max(self.slc.overridden_speed, self.slc_target + self.slc_offset) - v_ego_diff
      if self.slc.approach_speed and not self.slc.overridden_speed:
        # Even after early confirmation, approach gradually from the current road limit.
        slc_speed = self.slc.map_speed_limit + self.slc.offset_for(self.slc.map_speed_limit) - v_ego_diff
      if slc_speed >= CRUISING_SPEED:
        self.set_speed = min(self.set_speed, slc_speed)
        if not self.slc.overridden_speed and 0 < self.slc.approach_speed < self.set_speed:
          self.slc_approach_speed = self.slc.approach_speed
          self.set_speed = self.slc_approach_speed

    # FrogsGoMoo's Curve Speed Controller
    # Training gates itself on longActive, so it only records while the driver controls speed.
    self.csc.log_data(v_ego, sm)

    # Always logged, but it only affects the speed through the CSC and its map toggle.
    lateral_acceleration = self.csc.get_target_lateral_acceleration(sm, frogpilot_toggles)
    self.frogpilot_planner.map_curves.update(gps_position, v_ego, self.set_speed, lateral_acceleration, sm, frogpilot_toggles)

    # Only logged, it does not affect the speed.
    self.frogpilot_planner.camera_curves.update(gps_position, v_ego, lateral_acceleration, self.csc.get_curve_decel(), sm, frogpilot_toggles)

    if v_ego > CRUISING_SPEED and sm["controlsState"].enabled and frogpilot_toggles.curve_speed_controller:
      self.csc.update_target(v_ego, sm, frogpilot_toggles)

      # Arbitration below keeps this only while the curve target is the lowest cap.
      self.csc_controlling_speed = True

      self.csc_target = self.csc.target
    else:
      self.csc_controlling_speed = False
      self.csc.target_set = False

      self.csc_target = v_cruise

    if force_stop_enabled and not self.override_force_stop:
      self.forcing_stop |= not sm["carState"].standstill
      self.csc_controlling_speed = False

      self.tracked_model_length = max(self.tracked_model_length - (v_ego * DT_MDL), 0)
      v_cruise = min((self.tracked_model_length // PLANNER_TIME), v_cruise)

    else:
      self.forcing_stop = False

      self.tracked_model_length = self.frogpilot_planner.model_length

      # The CSC clamps to CRUISING_SPEED; that boundary is still a valid target.
      csc_target = self.csc_target if self.csc_target >= CRUISING_SPEED else v_cruise

      # Only bypass the normal turn acceleration limit when CSC lowers the cap.
      self.csc_controlling_speed &= CRUISING_SPEED <= self.csc_target < self.set_speed
      v_cruise = min(csc_target, self.set_speed)

    # Report the sign only when its cap wins arbitration and longitudinal control is active.
    self.slc_approach_distance = -1.
    if self.slc_approach_speed > 0 and not self.csc_controlling_speed and not self.forcing_stop:
      if sm["controlsState"].enabled and sm["carControl"].longActive and not sm["carState"].gasPressed:
        self.slc_approach_distance = self.slc.approach_distance

    return v_cruise
