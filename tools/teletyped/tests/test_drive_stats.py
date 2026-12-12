from __future__ import annotations

from types import SimpleNamespace
from typing import Any

import pytest

from openpilot.tools.teletyped import drive_stats, profiles
from openpilot.tools.teletyped.profiles.base import SteeringStatsConfig, VehicleStatsProfile
from openpilot.tools.teletyped.profiles.hyundai_i30 import HyundaiI30StatsProfile
from openpilot.tools.teletyped.profiles.lexus_ls600h import LexusLS600hStatsProfile


BASE_TIME_NS = 100 * 1_000_000_000


class FakeMessage(SimpleNamespace):
  def __init__(self, message_type: str, timestamp_ns: int, payload: Any) -> None:
    super().__init__(logMonoTime=timestamp_ns, **{message_type: payload})
    self.message_type = message_type

  def which(self) -> str:
    return self.message_type


def message(message_type: str, seconds: float, **payload: Any) -> FakeMessage:
  return FakeMessage(message_type, BASE_TIME_NS + int(seconds * 1e9), SimpleNamespace(**payload))


def can_message(seconds: float, *frames: tuple[int, int, bytes]) -> FakeMessage:
  payload = [SimpleNamespace(src=source, address=address, dat=data) for source, address, data in frames]
  return FakeMessage("can", BASE_TIME_NS + int(seconds * 1e9), payload)


def odometer_frame(km: float) -> tuple[int, int, bytes]:
  raw = round(km * 10)
  data = bytes([0, 0, 0, 0, 0, raw & 0xFF, (raw >> 8) & 0xFF, (raw >> 16) & 0xFF])
  return 0, 1264, data


def test_discover_drive_logs_groups_and_orders_segments(tmp_path) -> None:
  for segment, filename in ((2, "qlog"), (0, "rlog.bz2"), (1, "rlog")):
    segment_dir = tmp_path / f"2026-09-07--12-00-00--{segment}"
    segment_dir.mkdir()
    (segment_dir / filename).write_bytes(b"log")
  ignored = tmp_path / "not-a-route"
  ignored.mkdir()
  (ignored / "rlog").write_bytes(b"ignored")

  drives = drive_stats.discover_drive_logs(str(tmp_path))

  assert len(drives) == 1
  assert drives[0].name == "2026-09-07--12-00-00"
  assert [path.rsplit("--", 1)[-1].split("/", 1)[0] for path in drives[0].paths] == ["0", "1", "2"]


def test_i30_legacy_stats_match_engagement_and_torque_delta() -> None:
  analyzer = drive_stats.DriveAnalyzer("2026-09-07--12-00-00", "DONGLE")
  messages = [
    message(
      "initData",
      0,
      params=SimpleNamespace(
        entries=[
          SimpleNamespace(key="TRQISteeringToggle", value=b"0"),
        ]
      ),
    ),
    message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", openpilotLongitudinalControl=False),
    message("controlsState", 0, active=False),
    can_message(0.1, odometer_frame(100.0)),
    message("controlsState", 1, active=True),
    message("carState", 1.1, vEgo=20.0, steeringTorque=-0.2, steeringTorqueEps=0.0, steeringPressed=False),
    message("controlsState", 2, active=True),
    message("controlsState", 3, active=True),
    message("controlsState", 4, active=True),
    can_message(4.1, odometer_frame(100.1)),
    message("controlsState", 5, active=True),
    message("carState", 5.1, vEgo=20.0, steeringTorque=-3.4, steeringTorqueEps=0.0, steeringPressed=False),
    can_message(5.2, (1, 559, bytes(8))),
    can_message(5.3, odometer_frame(100.2)),
    message("controlsState", 6, active=False),
  ]

  analyzer.process_segment(messages)
  result = analyzer.result()

  assert result is not None
  assert result["vehicle_profile"] == "hyundai_i30_2014"
  assert result["active_time"] == 5 * 1_000_000_000
  assert result["engagement_pct"] == pytest.approx(83.33, abs=0.01)
  assert result["odo_distance"] == pytest.approx(0.2)
  assert result["engaged_distance"] == pytest.approx(0.2)
  assert result["steer_intervention_count"] == 1
  assert result["steer_intervention_source"] == "torque_delta"
  assert result["speed_buckets"]["road"]["steer_intervention_count"] == 1
  assert result["raw_disengagement_count"] == 1
  assert result["disengagement_count"] == 0
  assert result["disengagements_per_100km"] == 0.0
  assert result["disengagements_per_drive_hour"] is None
  assert result["disengagement_corrections"]["manual_shutdown_removed"] == 1


def test_disengagement_rates_exclude_only_final_unmatched_transition() -> None:
  analyzer = drive_stats.DriveAnalyzer(
    "2026-09-07--12-30-00",
    "DONGLE",
    HyundaiI30StatsProfile(),
  )
  analyzer.process_segment(
    [
      message("controlsState", 0, active=True),
      message("carState", 0.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      can_message(0.2, odometer_frame(100.0)),
      message("controlsState", 1, active=False),
      message("carState", 1.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      can_message(1.2, odometer_frame(100.5)),
      message("controlsState", 2, active=True),
      message("carState", 2.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      can_message(2.2, odometer_frame(101.0)),
      message("controlsState", 3, active=True),
      message("carState", 3.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      can_message(3.2, odometer_frame(101.5)),
      message("controlsState", 4, active=False),
      message("carState", 4.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      can_message(4.2, odometer_frame(102.0)),
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["raw_disengagement_count"] == 2
  assert result["disengagement_count"] == 1
  assert result["disengagements_per_100km"] == 50.0
  assert result["disengagements_per_drive_hour"] == 900.0
  assert result["disengagement_corrections"] == {
    "version": 1,
    "raw_count": 2,
    "corrected_count": 1,
    "manual_shutdown_removed": 1,
  }
  assert result["speed_buckets"]["road"]["raw_disengagement_count"] == 2
  assert result["speed_buckets"]["road"]["disengagement_count"] == 1
  assert result["speed_buckets"]["road"]["manual_shutdown_removed"] == 1
  assert result["speed_buckets"]["road"]["disengagements_per_100km"] == 1250.0
  assert result["speed_buckets"]["road"]["disengagements_per_drive_hour"] == 900.0


@pytest.mark.parametrize("profile", [HyundaiI30StatsProfile(), LexusLS600hStatsProfile()])
def test_non_intersection_disengagements_use_blinker_window_and_exclude_shutdown(profile) -> None:
  analyzer = drive_stats.DriveAnalyzer(
    "2026-09-07--12-40-00",
    "DONGLE",
    profile,
  )
  analyzer.process_segment(
    [
      message("controlsState", 0, active=True),
      message("carState", 1, vEgo=10.0, leftBlinker=True, rightBlinker=False),
      message("carState", 2, vEgo=10.0, leftBlinker=False, rightBlinker=False),
      message("controlsState", 8, active=False),  # Blinker in the eight-second lookback window.
      message("controlsState", 9, active=True),
      message("controlsState", 20, active=False),
      message("carState", 22, vEgo=10.0, leftBlinker=False, rightBlinker=True),  # Three-second lookahead window.
      message("carState", 24, vEgo=10.0, leftBlinker=False, rightBlinker=False),
      message("controlsState", 25, active=True),
      message("carState", 40, vEgo=10.0, leftBlinker=True, rightBlinker=True),  # Hazard lights are not turn intent.
      message("controlsState", 41, active=False),
      message("controlsState", 42, active=True),
      message("carState", 55, vEgo=10.0, leftBlinker=False, rightBlinker=False),
      message("controlsState", 56, active=False),  # Final manual shutdown.
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["vehicle_profile"] == profile.name
  assert result["steer_intervention_count"] == (0 if profile.supports_steering_interventions else None)
  assert result["raw_disengagement_count"] == 4
  assert result["disengagement_count"] == 3
  assert result["raw_non_intersection_disengagement_count"] == 2
  assert result["non_intersection_disengagement_count"] == 1
  assert result["blinker_related_disengagement_count"] == 2
  assert result["non_intersection_detection"] == {
    "version": 1,
    "method": "single_blinker_window",
    "lookback_seconds": 8,
    "lookahead_seconds": 3,
    "raw_count": 2,
    "corrected_count": 1,
    "blinker_related_count": 2,
    "manual_shutdown_removed": 1,
  }
  assert result["speed_buckets"]["city"]["raw_non_intersection_disengagement_count"] == 2
  assert result["speed_buckets"]["city"]["non_intersection_disengagement_count"] == 1
  assert result["speed_buckets"]["city"]["blinker_related_disengagement_count"] == 2


def test_speed_buckets_track_time_distance_and_shutdown_correction() -> None:
  analyzer = drive_stats.DriveAnalyzer(
    "2026-09-07--12-45-00",
    "DONGLE",
    HyundaiI30StatsProfile(),
  )
  analyzer.process_segment(
    [
      message("controlsState", 0, active=True),
      message("carState", 0, vEgo=10.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      message("carState", 1, vEgo=15.3, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      message("carState", 2, vEgo=25.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      message("carState", 3, vEgo=25.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
      message("controlsState", 3.1, active=False),
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["speed_bucket_version"] == 1
  assert result["distance_source"] == "integrated_v_ego"
  assert result["odo_distance"] == pytest.approx(0.05)
  assert result["speed_buckets"]["city"]["time_ns"] == 1_000_000_000
  assert result["speed_buckets"]["city"]["distance_km_raw"] == pytest.approx(0.01)
  assert result["speed_buckets"]["road"]["time_ns"] == 1_000_000_000
  assert result["speed_buckets"]["road"]["distance_km_raw"] == pytest.approx(0.0153)
  assert result["speed_buckets"]["highway"]["time_ns"] == 1_000_000_000
  assert result["speed_buckets"]["highway"]["distance_km_raw"] == pytest.approx(0.025)
  assert result["speed_buckets"]["highway"]["raw_disengagement_count"] == 1
  assert result["speed_buckets"]["highway"]["disengagement_count"] == 0
  assert result["speed_buckets"]["highway"]["manual_shutdown_removed"] == 1


@pytest.mark.parametrize("wall, fixes, expected", [
  (1700000000, [10, 11, 12], 1760000000),
  (1700000000, [10, 11], 1700000000),
  (1700000000, [10, 11, 42], 1700000000),
  (1759000000, [10, 11, 12], 1759000000),
])
def test_route_start_uses_consistent_gps_only_for_impossible_wall_time(wall, fixes, expected):
  analyzer = drive_stats.DriveAnalyzer("00000489--d20ab4f43f", "DONGLE")
  analyzer.process_segment([message("initData", 0, wallTimeNanos=wall * 10**9, gitCommitDate="'1750000000 2025-06-15'")])
  analyzer.process_segment([
    message("gpsLocation", 10 + i, hasFix=True, latitude=0, longitude=0, unixTimestampMillis=(1760000000 + dt) * 1000)
    for i, dt in enumerate(fixes)
  ])
  assert analyzer.recorded_at == drive_stats.datetime.fromtimestamp(expected, drive_stats.UTC).isoformat()


def test_upload_metadata_comes_from_route_messages() -> None:
  analyzer = drive_stats.DriveAnalyzer("00000489--d20ab4f43f", "DONGLE")
  analyzer.process_segment(
    [
      message(
        "initData",
        0,
        version="0.9.7",
        gitBranch="feature/stats",
        gitCommit="0123456789abcdef",
        gitCommitDate="2026-09-07T10:00:00Z",
        dirty=True,
        deviceType="tici",
        wallTimeNanos=1_788_777_600_000_000_000,
        params=SimpleNamespace(entries=[]),
      ),
      message("carParams", 0, carName="i30", carFingerprint="HYUNDAI_I30_GD_2014", openpilotLongitudinalControl=False),
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["car_name"] == "i30"
  assert result["car_fingerprint"] == "HYUNDAI_I30_GD_2014"
  assert result["git_branch"] == "feature/stats"
  assert result["git_commit"] == "0123456789abcdef"
  assert result["git_commit_date"] == "2026-09-07T10:00:00Z"
  assert result["git_dirty"] is True
  assert result["device_type"] == "tici"
  assert result["recorded_at"] == "2026-09-07T10:40:00+00:00"
  assert result["segment_count"] == 1


def test_i30_trqi_uses_hardware_steering_pressed() -> None:
  analyzer = drive_stats.DriveAnalyzer("2026-09-07--13-00-00", "DONGLE")
  analyzer.process_segment(
    [
      message(
        "initData",
        0,
        params=SimpleNamespace(
          entries=[
            SimpleNamespace(key="TRQISteeringToggle", value=b"1"),
          ]
        ),
      ),
      message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", openpilotLongitudinalControl=False),
      message("controlsState", 0, active=True),
      message("controlsState", 1, active=True),
      message("controlsState", 2, active=True),
      message("controlsState", 3, active=True),
      message("controlsState", 4, active=True),
      message("carState", 4.1, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=True),
      message("carState", 4.2, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=True),
      message("carState", 4.3, vEgo=20.0, steeringTorque=0.0, steeringTorqueEps=0.0, steeringPressed=False),
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["steer_intervention_count"] == 1
  assert result["steer_intervention_source"] == "steering_pressed"
  assert result["speed_buckets"]["road"]["steer_intervention_count"] == 1


def test_ls600h_uses_integrated_distance_and_leaves_steering_interventions_blank() -> None:
  analyzer = drive_stats.DriveAnalyzer("2026-09-07--13-30-00", "DONGLE")
  analyzer.process_segment(
    [
      message("carParams", 0, carName="toyota", carFingerprint="LEXUS_LS600h", openpilotLongitudinalControl=False),
      message("controlsState", 0, active=True),
      message("carState", 0, vEgo=20.0, steeringTorque=100.0, steeringTorqueEps=-100.0, steeringPressed=True),
      message("carState", 1, vEgo=20.0, steeringTorque=100.0, steeringTorqueEps=-100.0, steeringPressed=True),
      message("controlsState", 1, active=False),
    ]
  )

  result = analyzer.result()

  assert result is not None
  assert result["vehicle_profile"] == "lexus_ls600h_2013_17"
  assert result["distance_source"] == "integrated_v_ego"
  assert result["odo_distance"] == pytest.approx(0.02)
  assert result["engaged_distance"] == pytest.approx(0.02)
  assert result["steer_intervention_count"] is None
  assert result["steer_interventions_per_100km"] is None
  assert result["steer_intervention_source"] is None
  assert result["steering_mode"] == "hrr_torque"
  assert result["speed_buckets"]["road"]["steer_intervention_count"] is None
  assert result["speed_buckets"]["road"]["steer_interventions_per_100km"] is None


def test_logged_non_i30_metadata_overrides_cached_i30_profile() -> None:
  analyzer = drive_stats.DriveAnalyzer(
    "2026-09-07--14-00-00",
    "DONGLE",
    HyundaiI30StatsProfile(),
  )
  analyzer.process_segment(
    [
      message("carParams", 0, carName="toyota", carFingerprint="TOYOTA COROLLA TSS2 2019", openpilotLongitudinalControl=False),
    ]
  )

  assert analyzer.result() is None


def test_drive_stats_step_persists_payload_for_upload_retry(monkeypatch: pytest.MonkeyPatch) -> None:
  drive = drive_stats.DriveLogSet("2026-09-07--15-00-00", ("rlog",), "fingerprint")
  state: dict[str, Any] = {"version": drive_stats.DRIVE_STATS_SCHEMA_VERSION, "drives": {}}
  saved: list[dict[str, Any]] = []
  attempts = 0

  def save(updated: dict[str, Any]) -> None:
    saved.append({"version": updated["version"], "drives": {k: dict(v) for k, v in updated["drives"].items()}})

  def upload(stats: dict[str, Any], headers: dict[str, str]) -> bool:
    nonlocal attempts
    attempts += 1
    if attempts == 1:
      raise OSError("offline")
    return True

  monkeypatch.setattr(drive_stats, "discover_drive_logs", lambda: [drive])
  monkeypatch.setattr(drive_stats, "DRIVE_STATS_RETRY_INTERVAL", 0)
  monkeypatch.setattr(drive_stats, "_load_state", lambda: state)
  monkeypatch.setattr(drive_stats, "_save_state", save)
  monkeypatch.setattr(drive_stats, "_current_vehicle_profile", lambda: HyundaiI30StatsProfile())
  monkeypatch.setattr(drive_stats, "analyze_drive", lambda *args: {"drive": drive.name, "device_id": "DONGLE"})
  monkeypatch.setattr(drive_stats, "upload_drive_stats", upload)
  monkeypatch.setattr(drive_stats, "capture_exception", lambda _error: None)
  monkeypatch.setattr(drive_stats, "log", lambda *args: None)

  drive_stats.drive_stats_step("DONGLE", {"X-Device-JWT": "jwt"})
  assert state["drives"][drive.name]["status"] == "pending_upload"
  assert state["drives"][drive.name]["stats"]["drive"] == drive.name

  drive_stats.drive_stats_step("DONGLE", {"X-Device-JWT": "jwt"})
  assert state["drives"][drive.name]["status"] == "uploaded"
  assert "stats" not in state["drives"][drive.name]
  assert attempts == 2
  assert saved


@pytest.mark.parametrize("car_name,fingerprint,expected", [
  ("i30", "", "hyundai_i30_2014"),
  ("other", " hyundai_i30_gd_2014 ", "hyundai_i30_2014"),
  (" TOYOTA ", "lexus_ls600h", "lexus_ls600h_2013_17"),
  ("toyota", "LEXUS LS 600H 2013-17", "lexus_ls600h_2013_17"),
  ("other", "LEXUS_LS600H", None),
  ("toyota", "TOYOTA COROLLA TSS2 2019", None),
  ("", "", None),
])
def test_profile_registry_matches_only_supported_cars(car_name, fingerprint, expected):
  profile = profiles.select_vehicle_profile(car_name, fingerprint)
  assert (profile.name if profile else None) == expected


@pytest.mark.parametrize("sources,expected", [
  (("torque_delta",), 2),
  (("steering_pressed",), 1),
  ((), None),
])
def test_registered_profile_configures_analysis_without_vehicle_specific_core_changes(monkeypatch, sources, expected):
  class CustomStatsProfile(VehicleStatsProfile):
    name = "test_vehicle"
    car_names = frozenset({"test"})
    fingerprints = frozenset({"TEST CAR"})
    steering_mode = "test_eps"
    steering = SteeringStatsConfig(
      sources=sources, filter_window=1, intervention_threshold=4.0, resolution_threshold=1.0,
      intervention_timeout_ns=0, engagement_buffer_ns=0,
    )

    def decode_odometer_km(self, source, address, data):
      return data[0] * 0.1 if source == 7 and address == 123 and len(data) == 1 else None

  monkeypatch.setattr(profiles, "VEHICLE_PROFILES", (CustomStatsProfile(),))
  analyzer = drive_stats.DriveAnalyzer("test-route", "DONGLE")
  analyzer.process_segment([
    message("initData", 0, params=SimpleNamespace(entries=[SimpleNamespace(key="TRQISteeringToggle", value=b"1")])),
    message("carParams", 0, carName="test", carFingerprint="TEST CAR"),
    message("controlsState", 0, active=True),
    can_message(0, (7, 123, bytes([30])), odometer_frame(100)),
    *[message("carState", index, vEgo=20.0, steeringTorque=torque, steeringTorqueEps=0.0, steeringPressed=True)
      for index, torque in enumerate((2.0, 5.0, 5.0, 0.0, 5.0))],
    can_message(4, (7, 123, bytes([32])), odometer_frame(150)),
  ])
  result = analyzer.result()
  assert result is not None
  assert result["vehicle_profile"] == "test_vehicle"
  assert result["steering_mode"] == "test_eps"
  assert result["steer_intervention_source"] == (sources[0] if sources else None)
  assert result["steer_intervention_count"] == expected
  assert result["speed_buckets"]["road"]["steer_intervention_count"] == expected
  assert result["distance_source"] == "odometer"
  assert result["odo_distance"] == pytest.approx(0.2)


def test_i30_selects_late_legacy_feedback_without_losing_earlier_samples():
  analyzer = drive_stats.DriveAnalyzer("legacy-route", "DONGLE")
  analyzer.process_segment([
    message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014"),
    message("controlsState", 0, active=True),
    message("carState", 1, vEgo=20.0, steeringTorque=-0.2, steeringTorqueEps=0.0),
    message("carState", 11, vEgo=20.0, steeringTorque=-10.0, steeringTorqueEps=0.0),
  ])
  assert analyzer.result()["steer_intervention_count"] == 0  # No steeringPressed edge.
  analyzer.process_segment([can_message(12, (1, 559, bytes(8)))])
  assert analyzer.result()["steer_intervention_source"] == "torque_delta"
  assert analyzer.result()["steer_intervention_count"] == 1


def test_shared_profile_uses_each_routes_logged_parameters():
  legacy = drive_stats.DriveAnalyzer("legacy-route", "DONGLE")
  trqi = drive_stats.DriveAnalyzer("trqi-route", "DONGLE")
  for analyzer, enabled in ((legacy, b"0"), (trqi, b"1")):
    analyzer.process_segment([
      message("initData", 0, params=SimpleNamespace(entries=[SimpleNamespace(key="TRQISteeringToggle", value=enabled)])),
      message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014"),
    ])
  assert legacy.profile is trqi.profile
  assert legacy.result()["steer_intervention_source"] == "torque_delta"
  assert legacy.result()["steering_mode"] == "legacy_ssc"
  assert trqi.result()["steer_intervention_source"] == "steering_pressed"
  assert trqi.result()["steering_mode"] == "trqi_tq_delta"


@pytest.mark.parametrize("mode,toggle,expected_source,expected_count", [
  ("legacy_ssc", None, "torque_delta", 7),
  ("legacy_ssc", b"1", "torque_delta", 7),
  ("trqi_tq_delta", b"0", "steering_pressed", 3),
  ("trqi_tq_delta", None, "steering_pressed", 3),
])
def test_active_controller_mode_overrides_missing_or_changed_toggle(mode, toggle, expected_source, expected_count):
  analyzer = drive_stats.DriveAnalyzer("active-mode-route", "DONGLE")
  analyzer.process_segment([
    message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode=mode),
  ])
  analyzer.torque_intervention_count = 7
  analyzer.pressed_intervention_count = 3
  analyzer.speed_bucket_state["road"]["torque_intervention_count"] = 7
  analyzer.speed_bucket_state["road"]["pressed_intervention_count"] = 3
  if toggle is not None:
    analyzer.process_segment([
      message("initData", 1, params=SimpleNamespace(entries=[SimpleNamespace(key="TRQISteeringToggle", value=toggle)])),
    ])
  result = analyzer.result()
  assert result["steering_mode"] == mode
  assert result["steer_intervention_source"] == expected_source
  assert result["steer_intervention_count"] == expected_count
  assert result["speed_buckets"]["road"]["steer_intervention_count"] == expected_count


def test_active_modes_are_per_route_and_missing_later_metadata_does_not_erase_mode():
  legacy = drive_stats.DriveAnalyzer("legacy-route", "DONGLE")
  trqi = drive_stats.DriveAnalyzer("trqi-route", "DONGLE")
  for analyzer, mode in ((legacy, "legacy_ssc"), (trqi, "trqi_tq_delta")):
    analyzer.process_segment([
      message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode=mode),
      message("carParams", 1, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode=""),
    ])
  assert legacy.profile is trqi.profile
  assert legacy.result()["steering_mode"] == "legacy_ssc"
  assert trqi.result()["steering_mode"] == "trqi_tq_delta"


@pytest.mark.parametrize("modes", [
  ("legacy_ssc", "trqi_tq_delta", "legacy_ssc"),
  ("invalid-mode", "legacy_ssc"),
])
def test_conflicting_or_invalid_active_mode_is_unknown_with_no_mixed_intervention_rate(modes):
  analyzer = drive_stats.DriveAnalyzer("ambiguous-route", "DONGLE")
  analyzer.process_segment([
    message("initData", 0, params=SimpleNamespace(entries=[SimpleNamespace(key="TRQISteeringToggle", value=b"1")])),
    *[message("carParams", index, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode=mode)
      for index, mode in enumerate(modes)],
  ])
  result = analyzer.result()
  assert result["steering_mode"] == "unknown"
  assert result["steer_intervention_source"] is None
  assert result["steer_intervention_count"] is None
  assert result["steer_interventions_per_100km"] is None
  assert all(bucket["steer_intervention_count"] is None for bucket in result["speed_buckets"].values())


def test_old_logs_without_mode_or_toggle_remain_unknown_and_fixed_profiles_still_work():
  analyzer = drive_stats.DriveAnalyzer("old-route", "DONGLE")
  analyzer.process_segment([
    message("carParams", 0, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode=""),
  ])
  assert analyzer.result()["steering_mode"] == "unknown"
  analyzer.process_segment([
    message("carParams", 1, carName="i30", carFingerprint="HYUNDAI I30 GD 2014", steeringMode="legacy_ssc"),
    message("carParams", 2, carName="toyota", carFingerprint="LEXUS LS 600H 2013-17"),
  ])
  assert analyzer.active_steering_mode is None
  assert analyzer.result()["steering_mode"] == "hrr_torque"


@pytest.fixture
def stats_worker(tmp_path, monkeypatch: pytest.MonkeyPatch):
  realdata = tmp_path / "realdata"
  drive_name = "0000011a--d9d5ec8358"
  for segment in range(3):
    directory = realdata / f"{drive_name}--{segment}"
    directory.mkdir(parents=True)
    (directory / "rlog").write_bytes(b"log")

  discover = drive_stats.discover_drive_logs
  monkeypatch.setattr(drive_stats, "discover_drive_logs", lambda: discover(str(realdata)))
  monkeypatch.setattr(drive_stats, "_DRIVE_STATS_STATE_PATH", str(tmp_path / "stats-state.json"))
  monkeypatch.setattr(drive_stats, "DRIVE_STATS_ENABLED", True)
  monkeypatch.setattr(drive_stats, "_current_vehicle_profile", lambda: None)
  analyzed = []
  posted = []
  response = SimpleNamespace(status_code=201, raise_for_status=lambda: None)

  def analyze(*args):
    analyzed.append(args)
    return {"device_id": "DONGLE", "drive": drive_name, "schema_version": drive_stats.DRIVE_STATS_SCHEMA_VERSION}

  def post(url, **kwargs):
    posted.append((url, kwargs))
    return response

  def fail_on_exception(error: Exception) -> None:
    pytest.fail(str(error))

  monkeypatch.setattr(drive_stats, "analyze_drive", analyze)
  monkeypatch.setattr(drive_stats, "http_post", post)
  monkeypatch.setattr(drive_stats, "capture_exception", fail_on_exception)
  monkeypatch.setattr(drive_stats, "log", lambda *args: None)
  return SimpleNamespace(realdata=realdata, drive_name=drive_name, analyzed=analyzed, posted=posted, response=response)


@pytest.mark.parametrize("status_code", [201, 409])
@pytest.mark.parametrize("change", ["delete_segment", "compress_log"])
def test_uploaded_drive_stays_complete_when_logs_change(stats_worker, status_code: int, change: str) -> None:
  worker = stats_worker
  worker.response.status_code = status_code
  drive_stats.drive_stats_step("DONGLE", {})
  uploaded = drive_stats._load_state()["drives"][worker.drive_name]
  assert uploaded["status"] == "uploaded"
  assert len(worker.analyzed) == 1
  assert len(worker.posted) == 1

  log_path = worker.realdata / f"{worker.drive_name}--0" / "rlog"
  if change == "delete_segment":
    log_path.unlink()
    log_path.parent.rmdir()
  else:
    log_path.rename(log_path.with_name("rlog.bz2"))
  assert drive_stats.discover_drive_logs()[0].fingerprint != uploaded["fingerprint"]

  drive_stats.drive_stats_step("DONGLE", {})

  assert len(worker.analyzed) == 1
  assert len(worker.posted) == 1
  assert drive_stats._load_state()["drives"][worker.drive_name] == uploaded


def test_schema_upgrade_reprocesses_a_previously_uploaded_drive(stats_worker) -> None:
  worker = stats_worker
  drive = drive_stats.discover_drive_logs()[0]
  drive_stats._save_state({
    "version": drive_stats.DRIVE_STATS_SCHEMA_VERSION - 1,
    "drives": {drive.name: {"fingerprint": drive.fingerprint, "status": "uploaded"}},
  })

  drive_stats.drive_stats_step("DONGLE", {})

  assert len(worker.analyzed) == 1
  assert len(worker.posted) == 1
  state = drive_stats._load_state()
  assert state["version"] == drive_stats.DRIVE_STATS_SCHEMA_VERSION
  assert state["drives"][drive.name]["status"] == "uploaded"


@pytest.mark.parametrize("status", ["unsupported", "error"])
def test_unfinished_drive_is_reconsidered_when_its_logs_change(stats_worker, status: str) -> None:
  worker = stats_worker
  drive = drive_stats.discover_drive_logs()[0]
  drive_stats._save_state({
    "version": drive_stats.DRIVE_STATS_SCHEMA_VERSION,
    "drives": {drive.name: {"fingerprint": drive.fingerprint, "status": status}},
  })
  drive_stats.drive_stats_step("DONGLE", {})
  assert not worker.analyzed
  assert not worker.posted

  log_path = worker.realdata / f"{drive.name}--0" / "rlog"
  log_path.rename(log_path.with_name("rlog.bz2"))
  drive_stats.drive_stats_step("DONGLE", {})

  assert len(worker.analyzed) == 1
  assert len(worker.posted) == 1
  assert drive_stats._load_state()["drives"][drive.name]["status"] == "uploaded"
