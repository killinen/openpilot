# debug scripts

## [can_printer.py](can_printer.py)

```
usage: can_printer.py [-h] [--bus BUS] [--max_msg MAX_MSG] [--addr ADDR]

simple CAN data viewer

optional arguments:
  -h, --help         show this help message and exit
  --bus BUS          CAN bus to print out (default: 0)
  --max_msg MAX_MSG  max addr (default: None)
  --addr ADDR
```

## [hrr_can_test.py](hrr_can_test.py)

Interactive Panda test tool for the STM32G474 HRR CAN controller. It sends the brake (`0x2C6`)
and torque (`0x160`) frames continuously at `100 Hz` by default. Run it with the vehicle safely
secured and no one near the steering mechanism. The script uses `SAFETY_ALLOUTPUT` while running
and restores `SAFETY_SILENT` during shutdown.

Connect a Panda, choose the CAN bus with `--bus`, and start the tool from the openpilot checkout:

```bash
python3 selfdrive/debug/hrr_can_test.py --bus 2
```

If `--bus` is omitted, the script prompts for bus `0`, `1`, or `2`. The initial state is
disengaged with zero torque and the brake released. At the `hrr>` prompt:

- `e` engages by enabling both `REL` and `RELE`
- `x` disengages, sets torque to zero, and disables both relays
- `<Ncm>` sets torque directly in the range `-800..800` Ncm
- `d <samples>` sets active SVEC DLY in the range `0..127`; `0x636` and `0x639` report the value
- `a <tenths-deg>` sets active `ANGLE_OFFSET` in tenths of a degree. It corrects only
  the reported `OU_Angle - IN_Angle` diagnostic and the optional SVEC guard; it does not rotate
  the SVEC output or change `Driver_Torque`. For example, `a -45` sets `-4.5 deg`.
- `z <tenths-deg>` sets active `SVEC_ZERO_OFFSET` in tenths of a degree, in the reported
  torque-command sign convention. While both relays are commanded on, firmware adds this bias
  to the torque-derived SVEC delta. It shifts the center without reducing the full
  `-13.5..+13.5 deg` requested torque span, so the effective rotation can reach `+/-27.0 deg`.
  Use it to align zero requested torque with zero measured `Driver_Torque`.
- `w` persists the current DLY, `ANGLE_OFFSET`, and `SVEC_ZERO_OFFSET` together. The setting
  commands themselves are deliberately transient so calibration sweeps do not wear flash.
- `b 0` or `b 1` sets `BRAKE_PRESSED` to released or pressed
- `r 1` forces the Panda harness relay and disables firmware forwarding; `r 0` restores both
- `s` shows the current state
- `h` shows command help
- `q` safely shuts down and exits

The `RX` line above the prompt monitors HRR status frames on the selected bus. `device=ONLINE`
means the script has received an HRR status frame within the last `0.5 s`; `WAITING` changes to
`OFFLINE` if none arrive. It also displays the reported relay states and angle/torque feedback:

```text
RX device=ONLINE age=0.012s bus=2 REL=ON RELE=ON
   SVEC_Delta=+1.0deg Emulated_Torque=+250Ncm
   OU_Angle=92.4deg IN_Angle=91.4deg
```

`REL` and `RELE` come from `CANCTR_IOStatus` (`0x631`). `SVEC_Delta`, `Emulated_Torque`,
`OU_Angle`, and `IN_Angle` come from `HRR_AngleStatus` (`0x632`). Values are shown as `---`
until their first valid-length status frame is received. The `TX` line separately labels the
requested states as `REL_Cmd` and `RELE_Cmd`. `HRR_ConfigStatus` (`0x639`) reports all three
active settings, whether they differ from flash, and whether the last apply/save command succeeded.

For example:

```text
hrr> e
hrr> 250
hrr> b 1
hrr> x
hrr> q
```

Use `--dry-run` to exercise the prompt without opening a Panda or transmitting CAN frames, and
`--self-test` to verify the known frame encodings and exit:

```bash
python3 selfdrive/debug/hrr_can_test.py --bus 2 --dry-run
python3 selfdrive/debug/hrr_can_test.py --self-test
```

The streaming rate can be changed with `--rate-hz`:

```bash
python3 selfdrive/debug/hrr_can_test.py --bus 2 --rate-hz 50
```

Use `--force-harness-relay` to start with the Panda harness relay forced into intercept mode. Like
the UI's **Force Harness Relay On** option, this keeps CAN0 and CAN2 physically separated and
disables Panda firmware forwarding while active:

```bash
python3 selfdrive/debug/hrr_can_test.py --bus 2 --force-harness-relay
```

Pressing Ctrl-C, sending EOF, or entering `q` performs a safe shutdown: zero torque, relays off,
`BRAKE_PRESSED=1`, Panda safety set to `SAFETY_SILENT`, and any harness-relay force applied by the
script cleared with firmware forwarding restored.

## [hrr_torque_calibrate.py](hrr_torque_calibrate.py)

Guided stationary calibration of HRR `DLY` and `SVEC_ZERO_OFFSET` using Toyota/Lexus
`STEER_TORQUE_SENSOR` (`0x260`) Driver_Torque. It requires HRR firmware that reports
`HRR_ConfigStatus` (`0x639`) and supports transient commands 1..3/8 plus explicit save command 9.

```bash
python3 selfdrive/debug/hrr_torque_calibrate.py --bus 2 --torque-bus 0
```

The script reads the current DLY from HRR, prompts for the maximum sweep offset, and tests every
DLY in the clipped `current-offset..current+offset` range. Because DLY and zero offset can both
move stationary torque, it does not optimize them as independent sequential sweeps. For every DLY
candidate it probes the local zero-offset response, fits the zero-torque crossing, verifies that
crossing and its adjacent 0.1-degree values, then scores the pair from residual trimmed mean and
robust standard deviation. The best three pairs receive longer validation windows.

The tool then prompts for a small symmetric validation torque (`100 Ncm` by default; enter `0`
to disable). Each finalist runs the counterbalanced sequence
`+T -> 0 -> -T -> 0 -> -T -> 0 -> +T -> 0`. Loaded torque is not optimized toward zero:
the report instead compares signed response gain, positive/negative magnitude asymmetry, loaded
midpoint error, repeatability, loaded noise, and return-to-zero RMS. Counterbalancing separates
polarity-dependent behavior from slow mechanical or thermal drift. The final table ranks the
combined zero and loaded metrics and warns when the response is weak or lopsided, return-to-zero
is poor, repeatability is poor, or the selected value lies on a search boundary.

Each setting is applied with the resolver relays open, then measured while engaged at zero or the
chosen low validation torque. The default `600 Ncm` absolute Driver_Torque limit immediately aborts the run. Panda harness
intercept is forced and firmware forwarding disabled by default so real forwarded brake traffic
cannot fight the synthetic released-brake interlock stream; use `--no-force-harness-relay` only
when the bus topology is already isolated.

No sweep point writes flash. At the end the script displays the recommended coupled pair and asks
before sending the single save command. Declining, Ctrl-C, or an error restores the original active
DLY/zero pair; the already-persisted settings remain untouched. Protocol/optimizer checks need no
Panda:

```bash
python3 selfdrive/debug/hrr_torque_calibrate.py --self-test
```

The load can also be supplied non-interactively. Choose a value known not to rotate the steering
wheel on the secured vehicle:

```bash
python3 selfdrive/debug/hrr_torque_calibrate.py --dly-offset 10 --validation-torque 100
```

### Guided calibration on the device

On an LS600h, **Settings → Device → HRR Torque Calibration** runs the same calibration from the
device screen. Tapping *Connect to HRR* sets the `HrrTorqueCalibration` param; manager then stops
pandad and starts [hrr_torque_calibd.py](hrr_torque_calibd.py), which owns the Panda the same way
the script does. If the ignition is off, the screen asks you to turn it on. The device stays offroad
during calibration because pandad is not reporting ignition.

* **Default calibration** sweeps the current DLY ±5 with a 100 Ncm loaded check.
* **Advanced…** sets the DLY sweep centre, the sweep offset (up to ±20) and the validation torque
  (0–300 Ncm in 10 Ncm steps, 0 skips the loaded check).

* **Enter values manually…** sets DLY and `SVEC_ZERO_OFFSET` (0.1° steps) directly and saves them
  to flash after a confirmation, with no sweep or check.

Both the guided run and the script watch the EPS fault flags in `STEER_TORQUE_SENSOR` (0x260)
byte 0. A pending fault (`EPS_TORQUE_INVALID`) or an intermittent one (`EPS_FAULT` without
`EPS_FAULT_LATCHED`) is shown as a warning and listed as a CAUTION with the result; the run continues.
Flagged frames carry zeroed torque, so they are left out of every measurement. A hard fault (both
`EPS_FAULT` and `EPS_FAULT_LATCHED`, byte 0 `0x9E`) stops the run at once: the relays open and the
original pair is restored. It clears only with an ignition cycle. The run also refuses to start if
the EPS is already in a hard fault or reports off (`0x0E`).

Every other option uses the script's defaults. The result screen shows the recommendation with
PASS or CAUTION notes. *Save to HRR* writes it to flash; *Discard*, *Abort*, an error, or 10 minutes
without a decision restores the original active pair. The full text log is saved to
`/data/media/0/hrr_calibration/torque_<time>.log`. When the process finishes it clears the request
param, so manager starts pandad again.

## [hrr_angle_calibrate.py](hrr_angle_calibrate.py)

Guided electrical and steering-reference calibration for the HRR `IN_Angle` and `OU_Angle`
resolver estimators. The vehicle must be stationary and secured, with HRR relays open and torque
output interlocked. The tool uses the validated coarse `STEER_ANGLE` from
LS600h `0x25` (1.5-degree resolution), pairs that reference with the HRR's per-window signed RMS/covariance resolver
vectors on `0x637`, and asks the operator to sweep slowly center -> left -> right -> center,
covering at least 360 degrees between the leftmost and rightmost readings. Mechanical locks are
not required. Keep the sweep below approximately 30 degrees/second so consecutive 10 Hz projective
resolver vectors cannot cross the ambiguous 90-degree modulo-180 half-period.

```bash
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2
```

`--bus 2` is the HRR command/status bus. Panda reports received frames with their original source
bus, so the script reads `0x025` from vehicle bus 1 by default rather than expecting it to appear
as a receive frame on bus 2. Override that selection when needed, for example:

```bash
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --reference-bus 1
```

Press Enter once the display reports `READY`. The script robustly fits the resolver/steering ratio
and independent 2x2 IN/OU gain, skew, and phase-correction matrices before `atan2()`. Readiness
requires both sweep directions, at least 100 accepted samples, broad steering and resolver-phase
coverage, and no more than 1.5 degrees RMS or 5.0 degrees maximum steering-equivalent residual.
IN and OU measure opposite sides of the steering torsion bar, so a two-pass fit first estimates
both corrections, rejects samples whose corrected OU-IN relationship is more than 1.5 degrees
from its unloaded baseline, and refits on the retained samples. Coverage is checked again after
that filtering. Pause briefly and relax steering effort at several angles across both directions;
the operator does not need to hold a constant speed or reach the mechanical locks. The live
`low_torsion=accepted/total` count shows how many samples remain. `IN=RMS/max` is the primary
firmware acceptance metric because calibrated true angle is derived from IN; `OU=RMS/max` and
`torsion=RMS/max` remain visible as separate diagnostics instead of treating real torsion-bar
deflection as resolver calibration error.

The fitter retains timestamped `0x025` history, interpolates it at each `0x637` vector time, and automatically searches a bounded
`-0.20..+0.40 s` reference delay to compensate CAN transport and resolver-window latency. The
live result reports the selected delay as `lag=...s`; natural speed variation and direction
reversals give the fitter the information needed to distinguish timing delay from phase offset.
Matrix fitting runs on immutable snapshots in a background worker while the main loop continues
draining Panda CAN. This prevents fit computation from queueing frames and assigning stale
`0x025`/`0x637` traffic misleadingly recent host timestamps.
During upload, the script waits for the corresponding `0x635` staged-mask acknowledgement after
each coefficient and retries an unacknowledged frame. A firmware abort is reported before any
host cleanup command can clear its latched failure reason.
The LS600h resolver completes one 360-degree electrical revolution per 22.5 degrees of shaft
rotation. The RMS/covariance vectors are projective modulo 180 degrees, so their unwrapped phase
advances only 180 degrees per electrical revolution; the fitted signed phase-per-steer magnitude
must therefore be near 8.
The firmware stages the fit under a calibration session and commits the complete coefficient set
as an atomic record in the two-page CAL2 flash journal only after validating it. Interrupted
records are skipped, and reclamation is unnecessary until the journal is full. A failed or
interrupted recalibration leaves the previous committed calibration intact. With no valid enabled calibration, the original raw
modulo-180 estimator remains active.
An all-zero, reason-none calibration status immediately after the save command is reported as a
probable firmware reset during flash commit rather than as an ordinary coefficient rejection.
Reset breadcrumbs distinguish destination-page scanning from the physical
SRAM-resident erase operation. Firmware also retains the exact snapshot
doubleword and writer phase, and separates brownout/low-power, watchdog, and
other reset sources. The SRAM busy loop refreshes IWDG directly, while retained
exception markers distinguish NMI, HardFault, MemManage, BusFault, and
UsageFault recovery resets.
The decoded `0x635` status also reports the MCU factory flash capacity and
DBANK option, and firmware derives its reserved NVM addresses from that actual
capacity instead of assuming the 512 KiB CE layout.
During CAL2 save, firmware temporarily uses the maximum IWDG reload (roughly
eight seconds) and the host waits twelve seconds for either commit completion
or watchdog recovery.
Each transaction writes at most two missing snapshot-body doublewords. Status
reason `75` indicates durable partial progress; the calibrator automatically
starts another guarded session, retransmits the captured values, and resumes
the same uncommitted journal record until its commit marker can be written.
START and coefficient acknowledgements are retried to tolerate dropped CAN
frames.

Once a sweep has produced a `READY` fit, its ten transmitted values from commands `0x0B` through
`0x14` can be replayed without repeating the sweep. Supply each four-byte value as the displayed
little-endian word converted to a decimal or `0x`-prefixed integer:

```bash
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --reference-bus 0 \
  --replay-values 0xV11,0xV12,0xV13,0xV14,0xV15,0xV16,0xV17,0xV18,0xV19,0xV20
```

Replay still starts a fresh guarded calibration session, verifies live safety/vector/reference
inputs, acknowledges and retries every staged value, and requires confirmation before issuing
the atomic flash-commit command.

The script reads the steering reference directly from its vehicle-side receive bus and does **not**
bridge CAN0 and CAN2. It does not transmit or require a synthetic brake frame. Calibration
firmware independently forces zero SVEC delta, rejects torque/relay/test output commands, checks
both relay feedbacks open and requires the torque interlock. Normal CANCTR operation retains its
brake-frame interlock unchanged.

The stored mode can be selected explicitly without repeating the sweep:

```bash
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --status
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --legacy
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --calibrated
```

`--status` is read-only and prints the latest decoded `0x635` state and failure reason.
It also prints decoded `0x634` relay, raw-angle validity, mirror/CANCTR, brake age,
and torque-interlock details. The same details are captured automatically when
firmware aborts an active calibration. Firmware reports the specific failed hard
interlock rather than only a generic unsafe-state reason.
If the HRR resets during the redundant final flash validation, the replay accepts
the result only when reboot recovery reports a valid, enabled calibrated snapshot
whose sample count and RMS identity match the just-staged fit.
Replay aborts a stale RUNNING session before START. START and FINISH are
retry-safe with matching firmware; FINISH is retransmitted only while fresh
RUNNING status proves the firmware main loop is alive, avoiding queued retries
while flash work intentionally pauses status transmission.
`--calibrated` is rejected when no valid snapshot exists, and both mode commands wait for firmware
confirmation. Ctrl-C aborts the temporary session, preserves the previous calibration, restores
Panda to `SAFETY_SILENT`, and exits nonzero. Protocol-only checks do not require a Panda:

```bash
python3 selfdrive/debug/hrr_angle_calibrate.py --self-test
python3 selfdrive/debug/hrr_angle_calibrate.py --bus 2 --dry-run --yes
```

## [hrr_can_test_logged.py](hrr_can_test_logged.py)

Logged version of `hrr_can_test.py` with the same HRR controls and safe-shutdown behavior. In
addition to running the interactive test, it creates a standard openpilot route containing:

- `fcamera.hevc` for the road-camera video
- `rlog` with full-rate Panda RX frames published as `can` and script TX frames published as
  `sendcan`
- `qlog` with the normal service decimation, including only a subset of the CAN traffic
- `qcamera.ts` and any other camera files enabled by the existing logger parameters

Run it on a comma device from the openpilot checkout:

```bash
python3 selfdrive/debug/hrr_can_test_logged.py --bus 2
```

The tool starts `loggerd`, `encoderd`, and `camerad` when they are not already running. It reuses
existing instances and stops only the processes it started. Before showing the interactive prompt,
it waits for `loggerd` to subscribe to `can` and `sendcan`, creates or identifies the current
route, and verifies that the active segment's `fcamera.hevc` is growing. The route name and segment
path are printed at startup and again during shutdown.

Like `hrr_can_test.py`, this script opens Panda directly. Stop `pandad` and any other process that
owns Panda before running it. The usual options and prompt commands are supported, including:

```bash
python3 selfdrive/debug/hrr_can_test_logged.py --bus 2 --force-harness-relay
python3 selfdrive/debug/hrr_can_test_logged.py --bus 2 --rate-hz 50
python3 selfdrive/debug/hrr_can_test_logged.py --self-test
```

`--dry-run` still starts camera and route logging, but it does not open Panda or publish CAN
traffic.

The brake frame `0x2C6` is generated by the script, not copied from an incoming bus. Each streaming
cycle builds either the released payload `99 20 84` or pressed payload `9B 20 86` and transmits it
on the selected bus immediately before torque frame `0x160`. Panda is placed in
`SAFETY_ALLOUTPUT` with parameter `0`, so its CAN0-to-CAN2 software-forwarding hook is inactive.
Using `--force-harness-relay` or entering `r 1` also explicitly disables firmware forwarding and
keeps CAN0 and CAN2 physically separated.

The same transmitted frame can appear in the route twice without having been forwarded:

- `sendcan` with `src=<bus>` is the script's transmit request
- `can` with `src=<bus>+128` is Panda's returned transmit confirmation

Use the `rlog` for synchronized, full-rate CAN and `fcamera.hevc` analysis. The `qlog` is useful for
quick inspection but intentionally contains decimated `can` and `sendcan` messages. Files may
initially be named `rlog` and `qlog`; the uploader can later compress them to `rlog.bz2` and
`qlog.bz2`.

## [send_canctr_delta.py](send_canctr_delta.py)

Sends guarded CANCTR delta-control command `0x231` directly through Panda on bus 1. The script does
not use `sendcan` or `pandad`; it opens `Panda()`, forces `SAFETY_ALLOUTPUT`, sends the frame with
`panda.can_send(...)`, and restores `SAFETY_SILENT` on exit. By default it keeps resending the last
command every `100 ms` so the STM32 CANCTR watchdog stays fed; the script increments the 4-bit `Delta_Counter` on every transmit. Use `--once` for a single frame.

The command format is:
- CAN ID `0x231`
- payload `<hhBB>`
- bytes `0..1`: `DAC_Delta`
- bytes `2..3`: `DAC_Delta_Redundant`
- byte `4`: flags, bit0=`REL`, bit1=`RELE`, bits4..7=`Delta_Counter`
- byte `5`: checksum = `low8(id_lo + id_hi + bytes0..4)`

The current script takes a command value on `--voltage`.
In the default mode it converts that value as:
- `applied_voltage = -input/1000`
- then converts that voltage into DAC delta counts
- duplicates the delta into the redundant field
- computes the checksum byte

With `--TQ`, the same `--voltage` field and interactive values are interpreted as torque instead:
- `100 torque = 165` legacy input units = `0.165 V`
- the script first maps torque into the legacy input scale, then applies the usual `applied_voltage = -input/1000`

Typical use:

```bash
python3 send_canctr_delta.py --bus 1 --rel 1 --rele 1 --voltage 0
```

That sends zero delta and turns both relay bits on, then keeps resending that same command every `100 ms` until you stop the script.

```bash
python3 send_canctr_delta.py --bus 1 --rel 1 --rele 1 --voltage 1000
```

That applies `-1.0 V` relative command, because the script uses `applied_voltage = -input/1000`.

```bash
python3 send_canctr_delta.py --bus 1 --rel 0 --rele 0 --voltage -500
```

That applies `+0.5 V` relative command with both relay bits off.

Interactive mode:

The current command is sent immediately on startup and then resent every `100 ms` in the background.
`rel`, `rele`, `flags`, and value updates all transmit immediately and then become the new keepalive state.
Use `err` or `errors` at the interactive prompt to print the latest decoded `0x241 CANCTR_IOStatus`, including `DELTA_DLC_ERR`, `DELTA_MISMATCH`, `DELTA_CHECKSUM_ERR`, `DELTA_COUNTER_ERR`, `WATCHDOG_TIMEOUT`, `SNR_PAIR_ERR`, `EPS_PAIR_ERR`, and `OUTPUT_RANGE_ERR` when present.

```bash
python3 send_canctr_delta.py --interactive --bus 1 --rel 1 --rele 1 --voltage 0
```

Torque-input mode:

```bash
python3 send_canctr_delta.py --TQ --bus 1 --rel 1 --rele 1 --voltage 606.06
```

That sends about the same command as legacy input `1000`, so it applies about `-1.0 V` relative command.
With the new scaling, `100` torque corresponds to `165` legacy input, or `-0.165 V`.

```bash
python3 send_canctr_delta.py --interactive --TQ --bus 1 --rel 1 --rele 1 --voltage 0
```

Then at the `input>` prompt:
- press Enter to resend the current command
- type `1000` to send `-1.0 V`
- type `-500` to send `+0.5 V`

In `--TQ` mode the prompt changes to `tq>`:
- type `606.06` to send about `-1.0 V`
- type `303.03` to send about `-0.5 V`
- type `100` to send `-0.165 V`
- type `rel 0` or `rele 0` to change the stored relay bits
- type `flags 1 0` to set both relay bits together
- type `show` to print the current state
- type `q` to exit

```
usage: send_canctr_delta.py [-h] [--bus BUS] [--rel REL] [--rele RELE] [--voltage VOLTAGE] [--TQ] [--interactive] [--no-interactive] [--period-ms PERIOD_MS] [--once] [--monitor] [--no-monitor]
```

## [dump.py](dump.py)

```
usage: dump.py [-h] [--pipe] [--raw] [--json] [--dump-json] [--no-print] [--addr ADDR] [--values VALUES] [socket [socket ...]]

Dump communication sockets. See cereal/services.py for a complete list of available sockets.

positional arguments:
  socket           socket names to dump. defaults to all services defined in cereal

optional arguments:
  -h, --help       show this help message and exit
  --pipe
  --raw
  --json
  --dump-json
  --no-print
  --addr ADDR
  --values VALUES  values to monitor (instead of entire event)
```

## [vw_mqb_config.py](vw_mqb_config.py)

```
usage: vw_mqb_config.py [-h] [--debug] {enable,show,disable}

Shows Volkswagen EPS software and coding info, and enables or disables Heading Control
Assist (Lane Assist). Useful for enabling HCA on cars without factory Lane Assist that want
to use openpilot integrated at the CAN gateway (J533).

positional arguments:
  {enable,show,disable}
                        show or modify current EPS HCA config

optional arguments:
  -h, --help            show this help message and exit
  --debug               enable ISO-TP/UDS stack debugging output

This tool is meant to run directly on a vehicle-installed comma three, with
the openpilot/tmux processes stopped. It should also work on a separate PC with a USB-
attached comma panda. Vehicle ignition must be on. Recommend engine not be running when
making changes. Must turn ignition off and on again for any changes to take effect.
```
