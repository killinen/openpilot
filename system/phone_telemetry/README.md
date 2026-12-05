# Phone telemetry

On the comma, enable **Wi-Fi tethering** and **Phone telemetry** in
**Network → Advanced** while OFFROAD. Phone telemetry defaults to off.
Connect Android to the comma hotspot. Open **Pair phone** on the comma and
**Data source → Pair C3X** in the Android app, then scan the QR code. The paired
app can reconnect on the hotspot while ONROAD. Turning off **Phone telemetry**
stops the service and keeps the saved pairing. **Paired telemetry phone →
Forget** in the comma's advanced network settings revokes access. Pairing
another phone replaces the previous pairing.

The service binds to the standard hotspot IPv4 address on wlan0. With the
toggle on, manager starts it for a pairing request or for a paired phone.
It runs at normal scheduling priority with a positive nice value, away from
cores 3 and 4 on C3X. When an authenticated phone selects fields from
`carState`, `controlsState`, or
`deviceState`, the comma UI forwards samples from its existing subscriptions to
the exporter over a private Unix datagram socket at up to 5 Hz. The exporter
uses the original message timestamps and validity. This works offroad and onroad
without allocating a phone reader on any of those three source queues.

For other topics, direct MSGQ reader registrations are reused across field
changes and reconnects. MSGQ has 15 reader slots per topic, and a subscriber
that finds none free evicts every
reader of that topic, including controlsd. Slots aren't freed when a reader
closes. So the exporter subscribes to a topic only when its queue header shows
at least three slots would stay free; otherwise that topic's fields read as
invalid.

The catalog lists every number, on/off and enum field of the published Cereal
topics, read from the schema down to three levels below the topic, such as
`carControl.actuators.steer` and `controlsState.lateralControlState.torqueState.p`.
That is about 700 fields, with the hand-named ones in `catalog.py` first.
It includes GPS (`gpsLocation`, `gpsLocationExternal`, `gnssMeasurements`,
`liveLocationKalman`), so a paired phone can read the car's position. It leaves
out raw GNSS receiver data, video encoder indexes, and topics published less
than once a second, such as `carParams`. A field inside a union reads as
invalid while another member of that union is active.

The catalog also includes DBC-decoded CAN signals for the i30 and Toyota. For the
i30 it lists every signal of each DBC message seen on the car's buses
(`I30_BUSES` in `can_data.py`): bus 0, the TRQI and pedal side on bus 1, and
bus 129 for the frames openpilot sends on bus 1. That is about 520 signals,
read from the DBC at startup, with a few hand-named ones first. Toyota has a
short hand-picked list. Keys such as
`can.1.TRQI_VoltageStatus.SNR1_VIN` identify the bus, DBC message, and signal.
The active or most recently detected car determines the DBC. Select a CAN
signal to activate the passive decoder. It reads a bounded batch of recent
Cereal CAN messages, decodes the selected DBC messages, and returns just the
selected values in the same snapshots as the other telemetry.

## Wire protocol

TLS uses a device certificate with the hotspot IP in the SAN. The OFFROAD QR
contains the certificate's SHA-256 fingerprint and a one-time code that
expires after two minutes. The certificate itself is left out to keep the code
sparse enough for a phone camera. The phone accepts only a server certificate
with that fingerprint, then posts the code as JSON to `/pair`.
The comma persists the hash of the returned bearer token.

The app opens `/telemetry` as a WebSocket with that bearer token in the
Authorization header. It receives a versioned catalog and sends
`{"type":"select","revision":1,"fields":["carState.vEgo"]}`. The revision
increases on each selection change. The exporter sends at most five snapshots
per second, with a maximum of ten selected fields. A snapshot includes its
selection revision, the comma's monotonic time, and each reading's validity
and sample age in milliseconds. The app uses the age
to avoid adding repeated copies of a slower signal to its chart.

The exporter emits latest values and provides bounded backpressure on a slow
connection. Local relay writes are nonblocking, so a slow phone can miss a
sample without delaying the UI.
