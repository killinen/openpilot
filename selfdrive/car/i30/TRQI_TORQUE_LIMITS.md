# TRQI steering authority: 12 Nm window

Drive `00000602--b4a8333768` showed the host's 10 Nm torque ceiling, rather
than a TRQI DAC-voltage clamp. At controller elapsed 126.94–129.48 s and
approximately 48 km/h, the command held near -9.97 Nm, the EPS reported
approximately -10.7 Nm (peak magnitude 11.2), and further windup was blocked.
The controller saturation indicator was active for about 1.95 s. A second
example at 858–860 s hit the measured-output guard with only about -8.5 Nm
commanded and an EPS estimate reaching -10.6 Nm. Neither example had a
TRQI-owned limiter flag. Some other events include driver takeover and must
not be interpreted as unassisted ECU torque measurements.

The configured torque authority is increased 20%, from +/-10 to +/-12 Nm:

- `TrqiSteerLimitParams.MAX_STEERING_TQ` is 1200 Ncm.
- `STEER_MAX` is also 1200 Ncm, so steer 1.0 is 12 Nm (see "Steering unit" below).
- The measured EPS-output guard blocks further windup above 12 Nm while
  permitting unwind.
- Panda accepts at most 1201 Ncm, preserving its existing 1 Ncm boundary
  tolerance; firmware 0.2.3 clips requested output to 1200 Ncm.

The nominal host slew stays at 6 Nm/s. Kp/Ki, learned torque factors, driver
passthrough, CRC/counter/complement checks, firmware torque-step/sign-flip
checks, watchdogs and DAC-voltage bounds retain their previous values.

Deploy host and Panda code together, with TRQI 0.2.3. Merely changing the host
threshold would leave the controller, Panda or board at the earlier cap.
Openpilot's normal Panda signature check must activate the rebuilt Panda
firmware. Stage the matching A/B TRQI bundle for its ignition-startup update.
Until all components are updated, the lower remaining limit still applies.

This is commanded torque headroom and an EPS-estimate guard, not an increase
in the EPS hardware rating or a promise of exactly 20% more wheel torque.
The 3 m/s² curvature acceleration limit is separate and is not changed here.

Validation exercises both signs, the torque conversion and
slew, measured-output windup/unwind, lateral PID headroom and the Panda
transmit boundary with controls/CRC/counter/complement enforcement. Firmware
host tests cover the +/-1200 Ncm clamp, out-of-range flags, monotonic mapping
and the existing DAC-voltage window across the extended request domain.

The focused torque-command Panda tests pass for lateral and longitudinal
modes, including the extended boundary and the existing authentication and
controls checks. The full legacy Hyundai-community module also contains two
0x231 delta-command tests that fail identically on the original source because
that legacy command is not allowed by the transmit list. This change does not
re-enable it.

## Steering unit (2026-12-29)

Until 2026-12-29 steer 1.0 was 10 Nm and the controller was allowed to ask for 1.2.
Now steer 1.0 is the full 12 Nm and the range is the usual -1 to 1. The torque on
the wheel is the same as before:

- `TRQI_TORQUE_TUNE` holds the default tune in the new unit: latAccelFactor 2.220 x 1.2
  = 2.664, friction 0.1404 / 1.2 = 0.117. Kp and Ki work on lateral acceleration and
  don't change. Neither do the slew, catch-up and near-zero values, which are in Ncm.
- The integrator still freezes at a 10 Ncm gap between request and applied command
  (`LIMITED_GAP`). The general 0.01 limit would now be 12 Ncm.
- `torque_unit.py` converts the saved SteerLatAccel and SteerFriction, and what torqued
  has learned, at the first start. The saved default next to each setting tells its unit,
  so an old settings backup is converted too.
- Panda and the TRQI firmware count in Ncm and need no change.

Logs from before the change have `actuators.steer` in the old unit. Tell them apart by
`carParams.lateralTuning.torque.latAccelFactor` (2.22 or 2.66). After going back to older
code, set SteerLatAccel to 2.22 and SteerFriction to 0.14 by hand; otherwise it steers
about 17% too weakly.

## Catch-up slew (2026-11-17)

The nominal host slew is still 6 Ncm/frame. When the applied command lags the
request by more than `CATCHUP_GAP` (300 Ncm), windup and unwind may both move
`CATCHUP_DELTA` (15 Ncm/frame). This targets curve entry/exit, where the
request swings about 24 Nm in about 1.2 s while the nominal slew needs about 4 s.
Near-straight driving never opens a 3 Nm gap.

Catch-up is blocked:

- during the first `CATCHUP_ENGAGE_FRAMES` (1 s) of lateral control, so the engage ramp is unchanged;
- while the driver touches the wheel, and for `CATCHUP_HOLDOFF_FRAMES` (1 s) afterwards.
  SNR passthrough active (`steeringPressed`) or requested blocks both directions at any
  speed, at once. Pending does the same once it has lasted `CATCHUP_DRIVER_CONFIRM_FRAMES`
  (60 ms), and the analog estimate below needs the same time (added 2026-12-24). The firmware-identical `|SNR1-SNR2+95 mV|` at or above 170 mV (about
  0.5 Nm, read from `TRQI_VoltageStatus`) blocks windup. On its own, with no flag in the
  hold-off, it still allows unwind toward zero below 60 km/h
  (`CATCHUP_ANALOG_UNWIND_MAX_SPEED`, added 2026-11-20). That estimate rises about
  0.04 Nm per Nm of EPS output. On tight low-speed turn exits it tripped while openpilot
  held 8-12 Nm, blocked the unwind, and the car kept turning (00000640 at 128 s:
  0.040 1/m against 0.014 requested). Whether the driver's hands were on the wheel then is
  not known from the logs;
- during lane changes (added 2026-11-20). This covers a physical blinker, or the model lane
  change: controlsd sets `CC.leftBlinker` / `CC.rightBlinker` while `laneChangeState` is not
  off, which can outlast the blinker. It also covers `CATCHUP_LANE_CHANGE_HOLDOFF_FRAMES`
  (1 s) afterwards. The gate applies once speed has exceeded 50 km/h during the episode
  (`CATCHUP_LANE_CHANGE_MIN_SPEED`, latched until the hold-off ends). So a blinker at a
  slowly approached junction keeps catch-up, and crossing 50 km/h never switches policy
  mid-manoeuvre.

Windup catch-up also fades with speed (2026-11-20). It is 15 Ncm/frame up to 70 km/h,
then falls linearly to the nominal 6 at 90 km/h (`CATCHUP_WINDUP_FADE_BP`). Unwind keeps 15.

Curve exits (2026-12-24): unwind catch-up already starts at a 1 Nm lag
(`CATCHUP_UNWIND_GAP`) while the desired lateral accel is above 0.5 m/s^2 and the applied
command above 1.5 Nm. Below that the nominal slew and then the near-zero slow slew finish
the move. Every block listed above still applies.

Why: on 0000068a (tight 45-60 km/h curves) the car left curves about 0.38 s late. The wheel
sticks and jumps, and its inertia then makes 20-40 ms spikes on the driver-torque sensor.
Those held catch-up off for 45% of hands-off curve time and 69% of the moments it was needed.
With the 60 ms requirement the offline replay gives 1% and 5%, and all 8 driver takeovers
were still seen at least 90 ms before passthrough. Not yet confirmed on drives.

Why the lane-change gate: on the 575 km highway drive of 2026-11-20 (0000063e-00000640), catch-up fired in 45
of 46 lane changes. The 90th-percentile lane-change lateral jerk was 5.4 m/s^3 (wheel) and
5.9 (yaw), against 2.9 / 3.2 before catch-up. In a replay of the logged commands, the
physical blinker plus 1 s left fast steps in 4 of the 46; the model state removes those.
The windup fade is a precaution against fast highway torque build-up: it changed 1 of 132
ordinary highway curve entries, by at most 0.18 Nm. The sharp "curve entry" cases first
blamed on catch-up were lane-change tails.

The measured-output guard still blocks windup above 12 Nm. Panda only bounds
0x232 magnitude, and TRQI firmware allows 100 + 40 Ncm per frame, so neither
limit changes. In a closed-loop replay of 1.7 h of drives after 1bc81708a, the
catch-up slew cut ramp-lag episodes by 80-90% and p99.9 tracking error by 40%,
for +1-3% wheel twitch.
Rerun the offline simulator before changing these values; see `LATERAL_SIM.md`.

## Driver torque and rate limits in Panda (2026-12-21)

Before this, Panda bounded only the 0x232 magnitude. Other torque-sensor cars also get
rate limits and a limit against the driver, which is what makes openpilot's steering
override (pause, then resume) safe. `I30_TRQI_STEERING_LIMITS` now applies the generic
`steer_torque_cmd_checks`, and the host applies the same rule last, in
`apply_trqi_driver_torque_limits`, so Panda never has to block a frame. A blocked frame
breaks the 0x232 counter chain and ends in a TRQI fault.

- Rate up: 16 Ncm per frame (the 15 Ncm catch-up slew plus rounding). Unwinding toward
  zero is not limited. Real-time limit: 450 Ncm per 250 ms.
- Driver limit: toward the side the driver opposes, the command may not exceed
  `1201 + (100 + driver) * 2` Ncm. The first 1 Nm is free, because the SNR reading
  rises up to about 0.5 Nm with EPS load alone. 3 Nm of opposition caps the command at
  about 800 Ncm, and about 7 Nm removes it. Above the cap the command falls 30 Ncm per
  frame, inside the firmware's 100 + 40 Ncm step check.
- Driver torque is the TRQI's own reading of the steering sensor before injection:
  0x243 `SNR1_VIN - SNR2_VIN`, zeroed at -95 mV and scaled 342 mV/Nm, with the sign of
  the 0x232 command. Panda now requires 0x243 (CRC-8, 8-bit counter) in TRQI mode.
  `CR_Mdps_StrTq` cannot be used: in TRQI mode it reports the board's output, so it
  cannot see the driver until passthrough has already taken over.

The firmware's SNR passthrough still takes over at about 0.7 Nm after 150 ms. These
limits are the upstream-style backstop: OP torque yields in proportion to driver effort
from the first frames, and after a release it comes back from the reduced value at the
normal slew, with catch-up held off for 1 s.

The driver signal comes from the same board that injects torque, so it is not an
independent check of the TRQI itself. Panda and host share the formula. A randomised
replay of the host limiter against the Panda C code (346k frames, the host reading 0x243
up to 80 ms late) produced no blocked frames. The values are not yet tuned on logs.
