# i30 TRQI lateral: offline closed-loop simulator

An offline closed-loop simulator for the TRQI steering path lives **outside this repo** at
`~/OPstuff/i30_lat_sim/`. Its `README.md` covers setup, parameters, metrics and validation.

It replays logged i30 drives through a model of:

- `latcontrol_torque`: friction and its threshold, setpoint low-pass, FF scale, Kp/Ki;
- the host slew and limit logic in `carcontroller.py`, including the catch-up slew and the 12 Nm output hold;
- the TRQI firmware torque map;
- an EPS and rack plant fitted on logged torques.

The plant was replaced on 2026-12-24 ("plant 2"). It is fitted on the logged EPS input and output torque and wheel
angle of 37 drives at 40–125 km/h, and was scored on drives each fit had not seen. The rack has elastic friction in two
parts (stiff, and soft that winds up before it slips), damping that falls with wheel speed, and road tilt. The EPS output
also depends on how fast the torque and the wheel move. The old plant was tuned on event counts of one drive.

| Unseen drives | Log | Old plant | Plant 2 |
|---|---|---|---|
| Wiggles per min, 70–95 km/h | 2.8 | 4.7 | 3.4 |
| Wiggles per min, 95–125 km/h | 3.8 | 6.5 | 4.4 |
| Big jumps per min, 40–55 km/h | 3.5 | 2.5 | 2.4 |
| Big jumps per min, 55–70 km/h | 2.3 | 2.9 | 2.3 |

It is slightly worse for tracking error at 55–70 km/h.

The model's steering request is replayed from the log. An optional planner term (2026-12-13) corrects it
for how far the simulated car strays from the logged car, using a heading gain of about 0.9/s fitted on
10 h of logs (a pure-pursuit-like lane keeper with ~2 s lookahead). An angle-loop controller mode is also
available for comparison.

## When to use it

Run it before driving a change to any of these:

- `TrqiSteerLimitParams` slew or catch-up values (`values.py`);
- the TRQI rate limiter or output-torque guard (`carcontroller.py`);
- i30 torque-controller tuning: SteerFriction and its threshold, setpoint filter, FF scale, Kp scale, Ki;
- the TRQI firmware torque map shape.

Run `cand.py`, which compares each candidate against the settings on the car on the same drives. Look at twitch metrics
(big snaps, wiggles, straight twitch) and at tracking and ramp-lag metrics together. A change that
helps one usually costs the other.

## When not to use it

- **Absolute event counts.** Use it only to rank candidates against each other.
- **Model, planner or curvature changes.** Even with the planner term, the model's reaction is a linear
  approximation of a replayed request.
- **Driver takeover, passthrough or driver-gate behaviour.** Use unit tests for these.
- **Speeds below 40 km/h.** The plant has no data there. Above 95 km/h it is rough: the largest tracking errors
  are about 40% too high.
- **After an EPS, car or TRQI map change.** Refit the plant first (see "Plant 2" in its `README.md`).

## Units

Since 2026-12-29 steer 1.0 on the car is 12 Nm. The simulator and the friction values below still use the
old 10 Nm unit: SteerFriction on the car = simulated friction / 1.2, SteerLatAccel = simulated factor x 1.2.

## Decisions it informed

- **2026-11-05:** SteerFriction 0.14 with threshold 0.6, plus the 50 ms setpoint filter (1bc81708a).
- **2026-11-17:** catch-up slew of 15 Ncm/frame when |request − applied| > 300 Ncm, gated off on
  driver input. In replay it cut ramp-lag episodes by 80–90% and p99.9 tracking error by 40%, for
  +1–3% twitch.
- **2026-12-13:** near-zero slow slew in curves (`TrqiSteerLimitParams.NEAR_ZERO_*`): 2 Ncm/frame while
  |applied| < 0.75 Nm and desired lateral accel > 0.5 m/s². Prompted by a hold-then-snap limit cycle in
  a long curve (00000665 at 480 s). With the planner term at 40–95 km/h: big snaps −32%, straight twitch
  and tracking unchanged, request lag +7%. Not yet confirmed on drives. Plant 2 gives a smaller gain, about −21%
  big snaps (old plant in the same test −37%), and widening it to 0.3 m/s² adds almost nothing.
- **2026-12-24:** unwind catch-up from a 1 Nm lag in curves (`CATCHUP_UNWIND_*`), together with a 60 ms
  confirm time on the driver gate (`CATCHUP_DRIVER_CONFIRM_FRAMES`). The simulator has no driver gate, so
  it flattered the car: with a stand-in gate matched to 0000068a, the two changes give curve error −9 to
  −17%, p99.9 error −36 to −53%, big snaps −4 to −6%, wiggles unchanged. Plant 2 confirms it: curve error
  −14% over 13 drives at 40–95 km/h (old plant −8%). Not yet confirmed on drives.
- **2026-12-13:** angle control over TRQI was not adopted. Every angle-loop tuning traded calm against
  tracking: soft gains tracked worse (+27% error, ~2.5× drift events), stiff gains hunted on the EPS
  friction (up to 2× torque jitter). The limit is the EPS stick-slip, not the control variable.

After any such change ships, confirm it on real drives by comparing the same roads before and after.
Split by light (sun elevation) and rain: dark and rain alone make tracking worse by 9–40%.
