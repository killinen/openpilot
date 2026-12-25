# LS600h HRR lateral simulator

The closed-loop simulator for LS600h steering lives outside the repo at `~/OPstuff/ls600h_lat_sim/`.
Its `README.md` has the full method, file list and commands. This file records what it models and
what it has decided.

## What it models

- **Controller:** the `latcontrol_torque` replica, with the setpoint replayed from the logs.
- **HRR carcontroller:** low-pass α 0.3, rate limits 8.2 / 12.2 Ncm per frame, ±800 Ncm.
- **HRR firmware v0.1.1:** linear torque-sensor emulation in 0.1° steps, no filter.
- **OEM EPS assist map:** fitted from `steeringTorque` and `steeringTorqueEps`.
- **Rack:** elastic friction in two parts (stiff, and soft that winds up before it slips), damping,
  speed-dependent aligning stiffness and road tilt, with a disturbance bias for each window. The delay from
  command to wheel is 50-100 ms across the variants. Until 2026-12-24 the friction had one elastic part and there
  was no road tilt; until 2026-12-22 it was pure Coulomb friction and 30 ms.
- **Measurement:** the openpilot `VehicleModel`.
- **Planner (optional, 2026-12-13):** the logged setpoint is corrected by how the model reacts to
  tracking error: −0.9/s on the heading integral and +0.5/s² on its double integral of
  (sim − log) lateral acceleration, τ 1.5 s, 200 ms delay, fitted on 6.8 h of driving (R² 0.53).
  It is off by default.

The plant was fitted on 21 drives (routes `000001c5`–`00000221`) and refit on 2026-11-27 on 28
drives, which add 7 drives on the deadband map. On held-out routes it explains 92–95% of
steering-angle variance. The two fits agree, so the car's steering has not changed.

Refit on 2026-12-13 on 151 drives, with `00000247`–`000002c3` added: 12.5 h of clean engaged driving at
30–140 km/h. Friction came out at 44.8 (it was 41.7), and assist and damping moved by under 10%.
On held-out halves the new plants score 0.94–0.96, the same as the 28-drive plant on those halves
(within 0.002). The old plant was already general; the extra data narrows the spread between variants.

Changed on 2026-12-22 after a check against 110 December segments that no plant was fitted on. The assist
stage was right (correlation 0.99 with the logged EPS torque), but the rack was too sticky: at 1 Hz the wheel
moved 58-66% as much per command as on the car. With elastic friction and the longer delay it is 93-102%, and
squared wheel-angle error on those drives is 18-25% lower for all 9 variants. The new plant was fitted on 7
November drives.

Changed on 2026-12-24: two-part friction and road tilt, fitted on 39 drives and scored on drives each fit had not
seen. Wheel-angle error is 7-8% lower than with one-part elastic friction. Load- or speed-dependent friction, inertia,
tyre lag and damping that falls with wheel speed gave nothing.

**Plant facts** (units from the older plants):
- The EPS gives almost no assist below about 30 column-torque units, about 0.1 HRR command.
- Rack friction is about 40–48 EPS units on top of that (57–68 in the elastic model, reached gradually).
- So from rest the wheel only flexes slightly until the command reaches about 0.2.
- Assist falls with speed.

## Validation

Closed loop, sim vs log on 542 windows of 20 s:
- Torque rate matches within 2–4%.
- Small-correction gain matches within about 0.05, except at 30–50 km/h.
- RMS tracking error is 5–18% lower in the sim.
- Curve lag is under-predicted.

On 2026-12-13, against all 2,681 windows of the 151 drives, the sim's RMS error was 0.98 / 0.87 /
0.90 / 0.92 / 1.00 of the logged value in the 30–50 … 110–140 km/h bands. Torque rate matched within
2–4%, and curve lag below 70 km/h was still under-predicted (13% / 7% in the sim against 21% / 15% logged).
The drives on the newest settings (offset 0 and unscaled roll, 5d3e97441) are not validated yet,
because almost none of their engaged driving is above 30 km/h.

Out of sample (2026-11-27): the 2026-11-22 plant had never seen the map drives (877 windows) and
still matched them. RMS error was 0–10% low, torque rate within 2–4%, and the 50–70 km/h
small-correction gain was 0.70 in the sim vs 0.77 on the car.

On 2026-12-22, new plant on the December drives (Ki 0.6, offset 0, unscaled roll): RMS error 5-13% low above
50 km/h, no better than the old plant (110-140 km/h went from 0.99 to 0.95 of the logged value). Torque rate is
within about 5%.

On 2026-12-24, two-part friction on the same December drives: RMS error 0.92-0.95 of the logged value at 50-110 km/h (the
2026-12-22 plant 0.87-0.91) and 1.01 at 110-140. Curve lag is 13% at 90-110 km/h (log 13%, before 9%) and 18% at 110-140 (log 19%,
before 14%). Torque rate is 5-8% high (before 3-5%).

## Decisions

| Date | Change | Sim result, median of 9 plant fits, vs the previous setting | Commit |
|---|---|---|---|
| 2026-11-22 | Deadband map d0·tanh(out/0.3), d0 0 → 0.10 → 0 at 35/50/70/90 km/h | 50–70 km/h: slow error −15%, small-correction gain +0.09, torque rate +12%. Motorway unchanged | f4b77e807 |
| 2026-11-27 | Ki 0.45 → 0.6 | Tracking error −2 to −4% at every speed, torque rate +1–4%. The map is confirmed: removing it gives +15% error at 50–70 km/h | 54d265979 |
| 2026-12-13 | Ki 0.6 → 0.75 | 151-drive refit: tracking error −3%, slow error −4 to −5% at every speed, torque rate +2–4% (+1–2% with the planner term). All 9 plants agree. Ki 0.9 doubles both, with no tipping point | 9374716f2 |
| 2026-12-25 | Kp × (60/v)² below 60 km/h, at most ×11.8 (was flat 0.85 from the `SteerKP` toggle) | Wheel-angle error −39 / −38 / −20 / −11% at 10–20 / 20–30 / 30–40 / 40–50 km/h; command rate ×2.8 / ×1.7 / ×1.3 / ×1.1. 3 plants, patched sim. Below 30 km/h the plant is not fitted (33 windows); 60 ms more delay and 1.4× assist gave no runaway oscillation | this commit |

Also tested on 2026-11-22 and not shipped:
- **Removing the learned latAccelOffset:** looked worse at every speed. That result was invalid:
  each window started from the logged integral, which already cancelled the offset. `run(i0=...)`
  now sets the starting integral; use `i0='shift'` for steady comparisons that change the
  feedforward, and `i0='zero'` for behaviour right after engaging.
- **Friction 0.10:** small gain.

Also tested on 2026-11-27 and not shipped:
- **Map 0.075:** slightly worse than 0.10 everywhere.
- **Ki 0.75:** −4 to −7% error for +3–9% torque rate. Try it after clean drives on 0.6.
- **Kp 1.0:** −3 to −4% for +3–5%, a worse trade than Ki.
- **Map 0.10 held to 90 and faded by 110:** −11 to −14% at 70–110 km/h for +10–17% torque rate.
  That is a lower bound, in the band that had the 1.3 Hz limit cycle, and the motorway offset there
  is mostly the model's choice of line.

Re-checked on 2026-12-13 against the car's current config (map 0.10, Ki 0.6, offset 0, unscaled roll),
with the 9 old plants and the 9 new ones. Every result agrees to within 1 point, and turning on the
planner term changes no verdict (it roughly halves differences in curve lag):
- **No map:** +8 / +16 / +4% error at 30–50 / 50–70 / 70–90 km/h. The map is confirmed.
- **Map 0.075:** slightly worse.
- **Map 0.10 to 110:** −10 to −12% error at 70–110 km/h for +10–11% torque rate, a lower bound.
- **Ki 0.75:** −2 to −3% for +2–4%. Ki 0.45 would be +3–4% worse.
- **Kp 1.0, or friction 0.10:** −3 to −4% for +4–5%.
- **Learned offset again:** neutral in steady driving.
- **Scaled roll again:** +1–4% worse.

Re-checked on 2026-12-22 with the new plant: Ki 0.6, Ki 0.9, Kp 1.0, friction 0.15, no map, map to 110 and FF 1.45
give the same error and torque-rate changes as the old plant, to about 1-2 points. Ki 0.75 vs 0.6 is -1.5 to
-3% error for up to +2.6% torque rate.

Re-checked on 2026-12-24 with two-part friction: Ki 0.6, Ki 0.9, Kp 1.0, friction 0.10, no map and map to 110 all agree with
the 2026-12-22 plant to about 1-2 points, with and without the planner term.

## Limits

- **Fast motion:** above 1 Hz the simulated wheel moves only 0.4-0.8 as much as the real one, probably because there is
  no road shake. Before 2026-12-24 it moved too much above 110 km/h instead.
- **Low speed:** nothing is fitted below 30 km/h.
- **Jitter at high torque:** the sim does not show the 1.3 Hz motorway limit cycle, with either plant. It probably
  involves the driving model's reaction, which is only replayed from the logs. An earlier
  LS600h sim under-predicted the real torque-jitter rise from a friction change by 3–4 times, so
  treat a predicted jitter rise as a lower bound.
- **Lane position:** the setpoint is open loop, so the sim can't predict lane position. Slow
  tracking error is the drift proxy.
- **After engaging:** the `i0='zero'` drift test has not been checked against real engagements;
  only its direction (rightward with the learned offset) matches the car.
- **When to refit:** refit the plant after any HRR firmware, calibration or EPS change.
