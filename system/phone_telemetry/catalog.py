"""The read-only scalar Cereal fields available to paired phones.

The hand-named fields in NAMED come first. Every other scalar field of the published topics follows,
read from the Cereal schema down to three levels below the topic, such as carControl.actuators.steer.
"""

from typing import NamedTuple


class Field(NamedTuple):
  key: str
  label: str
  kind: str = "NUMBER"
  unit: str = ""
  displayScale: float = 1
  decimals: int = 0


class Path(NamedTuple):
  names: tuple[str, ...]  # Attribute names below the topic.
  unions: tuple[tuple[int, str], ...]  # (depth, name): the object at that depth must have which() == name.


NAMED = (
  Field("carState.vEgo", "Speed", unit="km/h", displayScale=3.6, decimals=1),
  Field("carState.aEgo", "Acceleration", unit="m/s²", decimals=2),
  Field("carState.steeringAngleDeg", "Steering angle", unit="°", decimals=1),
  Field("carState.steeringRateDeg", "Steering rate", unit="°/s", decimals=1),
  Field("carState.steeringTorque", "Driver steering torque", decimals=1),
  Field("carState.steeringTorqueEps", "EPS torque", decimals=1),
  Field("carState.steeringPressed", "Driver steering", "BOOLEAN"),
  Field("carState.brakePressed", "Brake pedal", "BOOLEAN"),
  Field("carState.gasPressed", "Accelerator pedal", "BOOLEAN"),
  Field("carState.standstill", "Standstill", "BOOLEAN"),
  Field("carState.canValid", "CAN valid", "BOOLEAN"),
  Field("carState.canTimeout", "CAN timeout", "BOOLEAN"),
  Field("carState.gearShifter", "Gear", "STATUS"),
  Field("controlsState.enabled", "Openpilot enabled", "BOOLEAN"),
  Field("controlsState.active", "Controls active", "BOOLEAN"),
  Field("controlsState.engageable", "Engageable", "BOOLEAN"),
  Field("controlsState.state", "Openpilot state", "STATUS"),
  Field("controlsState.alertStatus", "Alert status", "STATUS"),
  Field("controlsState.cumLagMs", "Controls loop lag", unit="ms", decimals=1),
  Field("controlsState.aTarget", "Target acceleration", unit="m/s²", decimals=2),
  Field("controlsState.curvature", "Curvature", unit="1/m", decimals=4),
  Field("controlsState.desiredCurvature", "Desired curvature", unit="1/m", decimals=4),
  Field("deviceState.thermalStatus", "Thermal status", "STATUS"),
  Field("deviceState.maxTempC", "Maximum device temperature", unit="°C", decimals=1),
  Field("deviceState.memoryUsagePercent", "Memory usage", unit="%"),
  Field("deviceState.freeSpacePercent", "Free storage", unit="%", decimals=1),
  Field("deviceState.powerDrawW", "Power draw", unit="W", decimals=1),
  Field("liveParameters.steerRatio", "Learned steer ratio", decimals=2),
  Field("liveParameters.angleOffsetAverageDeg", "Steering angle offset", unit="°", decimals=2),
  Field("liveTorqueParameters.latAccelFactorFiltered", "Learned lateral acceleration factor", decimals=3),
  Field("liveTorqueParameters.frictionCoefficientFiltered", "Learned steering friction", decimals=3),
)

MAX_DEPTH = 3
MIN_RATE_HZ = 1  # Slower topics would read as stale between messages.
# Raw receiver internals, video encoder indexes and log plumbing, which aren't useful as live values.
EXCLUDED_TOPICS = {"qcomGnss", "ubloxGnss", "gpsNMEA", "androidLog", "logMessage", "errorLogMessage"}
EXCLUDED_SUFFIXES = ("EncodeData", "EncodeIdx")
NO_DISCRIMINANT = 65535
INTEGERS = {"int8", "int16", "int32", "int64", "uint8", "uint16", "uint32", "uint64"}


def _walk(schema, prefix, unions, out):
  for name, field in schema.fields.items():
    if "deprecated" in name.lower():
      continue
    proto = field.proto
    member = unions + ((len(prefix), name),) if proto.discriminantValue != NO_DISCRIMINANT else unions
    if proto.which() == "group":
      if len(prefix) + 1 < MAX_DEPTH:
        _walk(field.schema, prefix + (name,), member, out)
      continue
    kind = proto.slot.type.which()
    if kind == "struct":
      if len(prefix) + 1 < MAX_DEPTH:
        _walk(field.schema, prefix + (name,), member, out)
    elif kind in INTEGERS or kind in ("float32", "float64", "bool", "enum"):
      out.append((Path(prefix + (name,), member), kind))


def _build():
  from cereal import log
  from cereal.services import SERVICE_LIST

  event = log.Event.schema
  found = {}
  for topic in sorted(SERVICE_LIST):
    service = SERVICE_LIST[topic]
    entry = event.fields.get(topic)
    if (topic in EXCLUDED_TOPICS or topic.endswith(EXCLUDED_SUFFIXES) or service.frequency < MIN_RATE_HZ
        or entry is None or entry.proto.which() != "slot" or entry.proto.slot.type.which() != "struct"):
      continue
    out = []
    _walk(entry.schema, (), (), out)
    for path, kind in out:
      found[f"{topic}." + ".".join(path.names)] = path, kind

  fields, paths = {}, {}
  for field in NAMED:
    paths[field.key] = found[field.key][0]
    fields[field.key] = field
  for key, (path, kind) in found.items():
    if key in fields:
      continue
    paths[key] = path
    label = ".".join(path.names)
    if kind == "bool":
      fields[key] = Field(key, label, "BOOLEAN")
    elif kind == "enum":
      fields[key] = Field(key, label, "STATUS")
    elif kind in INTEGERS:
      fields[key] = Field(key, label)
    else:
      coordinate = path.names[-1].lower() in ("latitude", "longitude")
      fields[key] = Field(key, label, decimals=6 if coordinate else 3)
  return fields, paths


FIELDS, PATHS = _build()
