"""Passive decoding of selected Cereal CAN signals with the vehicle's DBC."""

import functools
import math
import os
import re
import time
from collections import deque
from decimal import Decimal
from typing import NamedTuple

from openpilot.system.phone_telemetry.catalog import Field


I30_DBC = "hyundai_i30_2014"
MAX_BATCHES = 40
MAX_DRAIN = 20_000  # More than one full 10 MB MSGQ segment of can batches.
MAX_BATCH_AGE_NS = 500_000_000
STALE_MS = 1500


class CanField(NamedTuple):
  bus: int
  message: str
  signal: str
  label: str
  unit: str = ""
  decimals: int = 0
  kind: str = "NUMBER"

  @property
  def field(self):
    return Field(f"can.{self.bus}.{self.message}.{self.signal}", self.label, self.kind,
                 self.unit, decimals=self.decimals)


# Hand-named i30 signals, listed first. Every other DBC signal of the messages in I30_BUSES follows.
I30_NAMED = (
  CanField(0, "SAS1", "SAS_Angle", "CAN steering angle", "°", 1),
  CanField(0, "EMS1", "N", "CAN engine speed", "rpm"),
  CanField(0, "CLU1", "CF_Clu_Odometer", "CAN cluster odometer", "km", 1),
  CanField(1, "TRQI_AdcStatus", "SNR_Passthrough_Active", "TRQI passthrough active", kind="BOOLEAN"),
  CanField(1, "TRQI_IOStatus", "EPS_VREF", "TRQI EPS reference", "V", 3),
  CanField(1, "TRQI_IOStatus", "TorqueCal_Valid", "TRQI calibration valid", kind="BOOLEAN"),
  CanField(1, "TRQI_FaultStatus", "Any_TRQI_Limit", "TRQI limit", kind="BOOLEAN"),
  CanField(1, "TRQI_FaultStatus", "Host_Command_Limited", "TRQI host limited", kind="BOOLEAN"),
  CanField(1, "TRQI_FaultStatus", "CAN_RX_Overrun_Error", "TRQI CAN RX overrun", kind="BOOLEAN"),
  CanField(1, "TRQI_VoltageStatus", "SNR1_VIN", "TRQI sensor 1 voltage", "V", 3),
  CanField(1, "TRQI_VoltageStatus", "SNR2_VIN", "TRQI sensor 2 voltage", "V", 3),
  CanField(1, "TRQI_VoltageStatus", "EPS1_VIN", "TRQI EPS 1 voltage", "V", 3),
  CanField(1, "TRQI_VoltageStatus", "EPS2_VIN", "TRQI EPS 2 voltage", "V", 3),
  CanField(1, "TRQI_TorqueMapDebug", "MapDebug_InputTorque", "TRQI mapped torque input", "Ncm"),
  CanField(1, "TRQI_TorqueMapDebug", "MapDebug_OutputTorque", "TRQI mapped torque output", "Ncm"),
  CanField(1, "TRQI_McuStatus", "Mcu_Temperature", "TRQI MCU temperature", "°C", 1),
  CanField(1, "TRQI_McuStatus", "Main_Loop_Max_Interval", "TRQI max loop interval", "ms"),
  CanField(1, "TRQI_SafetyStatus", "Brake_Active", "TRQI brake active", kind="BOOLEAN"),
)

# DBC messages seen on each bus of the i30 in drive 0000065c (2026-11-28). Bus 129 carries the
# frames openpilot itself sends on bus 1.
I30_BUSES = {
  0: ("EMS_DCT1", "EMS_DCT2", "EngFrzFrm1", "EngFrzFrm2", "YRS1", "YRS2", "YRS3", "TCS1", "TCS5", "VSM1",
      "VSM2", "EMS_H2", "ESP2", "EMS1", "EMS2", "EMS4", "EMS5", "EMS6", "SAS1", "FATC", "WHL_PUL", "CLU1",
      "CLU2", "CLU3", "MDPS1"),
  1: ("GAS_SENSOR", "STEERING_STATUS", "TRQI_AdcStatus", "TRQI_IOStatus", "TRQI_FaultStatus",
      "TRQI_VoltageStatus", "TRQI_TorqueMapDebug", "TRQI_McuStatus", "TRQI_SafetyStatus", "TRQI_FirmwareInfo",
      "TRQI_UpdateInfo", "TRQI_UpdateCompatibility", "TRQI_BootDiagnostic"),
  129: ("EMS_DCT2", "VSM2", "TCS5", "EMS2", "GAS_COMMAND", "TRQI_TorqueCmd"),
}

SIGNAL = re.compile(r'\s*SG_ (\w+)\s*:\s*\d+\|(\d+)@[01][+-]\s*\(([^,]+),[^)]+\)\s*\[[^]]*\]\s*"([^"]*)"')
MESSAGE = re.compile(r"BO_ \d+ (\w+)\s*:")


def dbc_signals(dbc):
  """Map each message in a DBC to its (signal, bit size, factor, unit) tuples, in file order."""
  from opendbc import DBC_PATH

  messages, current = {}, None
  with open(os.path.join(DBC_PATH, dbc + ".dbc"), encoding="utf-8", errors="replace") as f:
    for line in f:
      if match := MESSAGE.match(line):
        current = messages.setdefault(match.group(1), [])
      elif current is not None and (match := SIGNAL.match(line)):
        name, size, factor, unit = match.groups()
        current.append((name, int(size), float(factor), unit[:16]))
      elif not line.strip():
        current = None
  return messages


def display_decimals(factor):
  if factor == 0 or not math.isfinite(factor):
    return 0
  return min(4, max(0, -Decimal(repr(abs(factor))).normalize().as_tuple().exponent))


@functools.cache
def i30_fields():
  named = {(field.bus, field.message, field.signal): field for field in I30_NAMED}
  fields = list(I30_NAMED)
  signals = dbc_signals(I30_DBC)
  for bus, messages in I30_BUSES.items():
    suffix = " (sent on bus 1)" if bus == 129 else ""
    for message in messages:
      for signal, size, factor, unit in signals.get(message, ()):
        if (bus, message, signal) not in named:
          boolean = size == 1 and factor == 1
          fields.append(CanField(bus, message, signal, f"{message} {signal}{suffix}", "" if boolean else unit,
                                 0 if boolean else display_decimals(factor), "BOOLEAN" if boolean else "NUMBER"))
  return tuple(fields)

TOYOTA_FIELDS = (
  CanField(0, "STEER_ANGLE_SENSOR", "STEER_ANGLE", "CAN steering angle", "°", 1),
  CanField(0, "STEER_ANGLE_SENSOR", "STEER_RATE", "CAN steering rate", "°/s", 1),
  CanField(0, "STEER_TORQUE_SENSOR", "STEER_TORQUE_EPS", "CAN EPS torque"),
  CanField(0, "STEER_TORQUE_SENSOR", "STEER_TORQUE_DRIVER", "CAN driver steering torque"),
  CanField(0, "WHEEL_SPEEDS", "WHEEL_SPEED_FL", "CAN front left wheel speed", "km/h", 1),
  CanField(0, "WHEEL_SPEEDS", "WHEEL_SPEED_FR", "CAN front right wheel speed", "km/h", 1),
  CanField(0, "WHEEL_SPEEDS", "WHEEL_SPEED_RL", "CAN rear left wheel speed", "km/h", 1),
  CanField(0, "WHEEL_SPEEDS", "WHEEL_SPEED_RR", "CAN rear right wheel speed", "km/h", 1),
)


class CanProfile(NamedTuple):
  dbc: str
  fields: tuple[CanField, ...]


def car_identity(raw):
  from cereal import car

  if raw:
    with car.CarParams.from_bytes(raw) as cp:
      return cp.carName, cp.carFingerprint
  return "", ""


def profile_for(identity):
  family, fingerprint = identity
  if family == "i30":
    return CanProfile(I30_DBC, i30_fields())
  if family == "toyota":
    from openpilot.selfdrive.car.toyota.values import DBC

    dbc = DBC.get(fingerprint, {}).get("pt")
    if dbc:
      return CanProfile(dbc, TOYOTA_FIELDS)
  return None


def boot_nanos():
  # pandad timestamps Cereal can batches with CLOCK_BOOTTIME.
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class CanDecoder:
  def __init__(self, profile):
    self.profile = profile
    self.fields = {signal.field.key: signal for signal in profile.fields}
    self.parsers = {}
    self.messages = {}
    self.start_ns = 0
    self.invalid_ns = 0

  def select(self, keys):
    messages = {}
    for key in keys:
      field = self.fields[key]
      messages.setdefault(field.bus, set()).add(field.message)
    if messages != self.messages:
      self.parsers = {}
      if messages:
        from opendbc.can.parser import CANParser
        self.parsers = {bus: CANParser(self.profile.dbc, [(name, 0) for name in sorted(names)], bus)
                        for bus, names in messages.items()}
      self.messages = messages
      self.start_ns = boot_nanos()
      self.invalid_ns = 0

  def read(self, keys, sock):
    from cereal import messaging

    # The reader is kept across selections and sessions, so it can be far behind. Drain it without
    # decoding and keep only the newest batches; the 500 ms age limit discards anything older anyway.
    recent = deque(maxlen=MAX_BATCHES)
    for _ in range(MAX_DRAIN if sock is not None else 0):  # None: no free can reader slot yet.
      data = sock.receive(non_blocking=True)
      if data is None:
        break
      recent.append(data)

    oldest_ns = max(self.start_ns, boot_nanos() - MAX_BATCH_AGE_NS)
    batches = []
    for data in recent:
      event = messaging.log_from_bytes(data)
      if event.logMonoTime >= oldest_ns:
        if event.valid:
          batches.append(data)
        else:
          self.invalid_ns = event.logMonoTime
          batches.clear()
    if batches:
      for parser in self.parsers.values():
        parser.update_strings(batches)

    readings = {}
    now_ns = boot_nanos()
    for key in keys:
      field = self.fields[key]
      parser = self.parsers[field.bus]
      sample_ns = parser.ts_nanos[field.message].get(field.signal, 0)
      age_ms = max(0, (now_ns - sample_ns) // 1_000_000) if sample_ns else 0
      value = parser.vl[field.message].get(field.signal)
      valid = sample_ns > self.invalid_ns and age_ms <= STALE_MS and value is not None and math.isfinite(value)
      if valid and field.kind == "BOOLEAN":
        value = bool(value)
      readings[key] = {"value": value if valid else None, "valid": valid, "ageMs": age_ms}
    return readings
