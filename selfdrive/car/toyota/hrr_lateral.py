"""LS600h HRR lateral tuning.

The LS600h steers through the external HRR controller (it emulates the column torque sensor), so the
OEM EPS assist map and rack friction sit between openpilot and the rack. These schedules compensate for
that plant and belong to the HRR car only. Evaluate changes offline with ~/OPstuff/ls600h_lat_sim first
(see LATERAL_SIM.md).
"""
import numpy as np

from openpilot.common.numpy_fast import interp

# Steady curves lagged the setpoint by 22-26% with Ki 0.3. Ki averages measurement noise, unlike
# friction or Kp, which raised jitter most at motorway speed. 0.45 shipped first. In the LS600h sim
# (2026-11-27, refit on 28 drives with the deadband map) 0.6 cut tracking error 2-4% at every speed
# for 1-4% more torque rate, a better trade than Kp 1.0. Refit on 151 drives (2026-12-13), 0.75 against
# 0.6 cut tracking error a further 3% and slow error 4-5% at every speed, for 2-4% more torque rate
# (1-2% with the planner modelled). All 9 plant fits agreed, and up to 0.9 there was no tipping point.
TORQUE_KI = 0.75

# The SteerKP toggle is one gain for all speeds. The error is in lateral acceleration, which for the same
# wheel angle error shrinks with speed squared, so below 40 km/h the command stayed in the EPS deadband:
# at 10-20 km/h only 2% of a wheel error over 4 deg was corrected within 1 s, against 95% at 50-70 km/h.
# Below 60 km/h the gain grows as 1/v^2, which keeps it constant per degree of wheel angle. From 60 km/h up
# the toggle value applies as before. In the LS600h sim (2026-12-25) wheel error fell about 38% at 10-30 km/h
# and 20% at 30-40. The sim is not fitted below 30 km/h, hence the cap (Kp 10 with the toggle at 0.85).
KP_FULL_SPEED_KPH = 60.0
KP_MAX_SCALE = 10.0 / 0.85
_KP_SPEEDS_KPH = np.append(np.arange(0.0, KP_FULL_SPEED_KPH, 1.0), KP_FULL_SPEED_KPH)
_KP_SPEEDS = _KP_SPEEDS_KPH / 3.6
_KP_SCALES = np.minimum((KP_FULL_SPEED_KPH / np.maximum(_KP_SPEEDS_KPH, 1.0)) ** 2, KP_MAX_SCALE)

# The learned latAccelOffset (about -0.13) pushed right on flat road, and the integral spent about
# 0.19 cancelling it. The integral starts from zero at each engagement, so the car drifted about
# 0.3 m right in the first 10 s. EPS column torque on straights follows road roll and is about zero
# on flat road, also when driving by hand, so the roll estimate needs no offset. In the LS600h sim
# (2026-12-10), 0 with the roll term outside the feedforward scale removed most of that drift at
# 70-140 km/h and was neutral in steady driving.
TORQUE_LAT_ACCEL_OFFSET = 0.0


def torque_kp(k_p: list) -> list:
  return [_KP_SPEEDS, np.interp(_KP_SPEEDS, k_p[0], k_p[1]) * _KP_SCALES]


def torque_feedforward_scale(v_ego: float) -> float:
  # Temporary motion-response compensation for HRR v0.1. 1.45 at motorway speed rang at about 1.3 Hz
  # in high-torque curves (routes 000001f8/f9, 96-123 km/h), which 1.25 rarely did, so it tapers back
  # to 1.25 from 70 to 90 km/h. Below 40 km/h there is almost no engaged data, so it tapers to 1.0 at
  # 30 km/h. Remove when validated HRR firmware owns this.
  return float(interp(v_ego * 3.6, [30.0, 40.0, 50.0, 70.0, 90.0], [1.0, 1.15, 1.45, 1.45, 1.25]))


def torque_deadband_comp(v_ego: float) -> float:
  # Below about 0.1 command the EPS gives almost no assist, and rack friction adds about 45 EPS units
  # more, so the wheel does not move until the command reaches about 0.2. At 30-70 km/h the car sat
  # 0.10-0.15 m right of where the model asked and steered too little of its small corrections.
  # In the LS600h sim (2026-11-22, 21 drives) 0.10 at 50-70 km/h cut slow tracking error 15% for 12%
  # more torque rate. Keeping 0.035 at 90 and tapering to zero at 110 reduced simulated slow error
  # about 4% at 70-110 km/h for 4-5% more torque rate. Real steering jitter may increase more.
  return float(interp(v_ego * 3.6, [35.0, 50.0, 70.0, 90.0, 110.0], [0.0, 0.10, 0.10, 0.035, 0.0]))
