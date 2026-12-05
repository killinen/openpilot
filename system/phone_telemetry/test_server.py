import asyncio
import base64
import hashlib
import json
import socket
import struct
import time
from pathlib import Path

import pytest

from aiohttp import ClientSession, Fingerprint, WSCloseCode, WSMsgType, web
from cereal import car, messaging

from openpilot.common.params import Params
from openpilot.system.phone_telemetry.can_data import (CanDecoder, I30_BUSES, I30_NAMED, boot_nanos, dbc_signals,
                                                       display_decimals, profile_for)
from openpilot.system.phone_telemetry.catalog import FIELDS, NAMED, PATHS
from openpilot.system.phone_telemetry import server as server_module
from openpilot.system.phone_telemetry.server import (
  CerealReader, ENABLED, MAX_EXISTING_READERS, PAIR_REQUEST, PAIR_RESPONSE, TOKEN_HASH, Pairing, TelemetryServer, listen_socket,
  msgq_readers, run, parse_selection, read_path, tls_identity,
)


class TestPhoneTelemetry:
  @pytest.fixture
  def local_server(self, tmp_path):
    def run(check):
      asyncio.run(self.with_server(tmp_path, check))
    return run

  async def with_server(self, tmp_path, check):
    self.params = Params(str(tmp_path))
    self.params.put_bool(ENABLED, True)
    self.params.put_bool("IsOffroad", True)
    context, fingerprint, certificate = tls_identity(tmp_path / "tls")
    assert hashlib.sha256(base64.urlsafe_b64decode(certificate)).hexdigest() == fingerprint
    self.fingerprint = Fingerprint(bytes.fromhex(fingerprint))
    self.pairing = Pairing(self.params, fingerprint)
    self.reader = CerealReader(tmp_path / "tls")
    self.server = TelemetryServer(self.params, self.pairing, self.reader)
    runner = web.AppRunner(self.server.app(), access_log=None)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0, ssl_context=context)
    await site.start()
    self.address = f"https://127.0.0.1:{runner.addresses[0][1]}"
    try:
      async with ClientSession() as self.client:
        await check()
    finally:
      await runner.cleanup()

  def request_pairing(self):
    self.params.put(PAIR_REQUEST, b"a" * 32)
    self.pairing.refresh()
    envelope = json.loads(self.params.get(PAIR_RESPONSE))
    return json.loads(envelope["qr"])["code"]

  async def pair(self, code):
    async with self.client.post(self.address + "/pair", json={"code": code}, ssl=self.fingerprint) as response:
      return response.status, await response.json() if response.status == 200 else {}

  def test_pairing_and_stream_onroad(self, local_server):
    local_server(self.pairing_and_stream_onroad)

  async def pairing_and_stream_onroad(self):
    self.params.put_bool("IsOnroad", True)
    self.params.put(PAIR_REQUEST, b"a" * 32)
    self.pairing.refresh()
    assert self.params.get(PAIR_RESPONSE) is None
    self.params.put_bool("IsOnroad", False)
    code = self.request_pairing()
    self.params.put_bool("IsOnroad", True)
    assert (await self.pair(code))[0] == 401
    self.params.put_bool("IsOnroad", False)
    status, pairing = await self.pair(code)
    assert status == 200
    token = pairing["token"]
    assert (await self.pair(code))[0] == 401
    assert token.encode() not in self.params.get(TOKEN_HASH)

    self.params.put_bool("IsOnroad", True)
    fields = ["carState.vEgo", "controlsState.active", "deviceState.thermalStatus"]
    topics = [key.split(".")[0] for key in fields]
    # Fill all source reader slots before the phone makes its first selection.
    publishers = [messaging.pub_sock(topic) for topic in topics]
    readers = [messaging.sub_sock(topic) for topic in topics for _ in range(15)]
    assert len(publishers) == 3 and len(readers) == 45
    headers = {"Authorization": "Bearer " + token}
    async with self.client.ws_connect(self.address + "/telemetry", headers=headers, ssl=self.fingerprint) as ws:
      catalog = await ws.receive_json(timeout=2)
      assert catalog["type"] == "catalog"
      assert catalog["rateHz"] == 5
      await asyncio.sleep(0.25)
      assert not self.reader.sockets
      await ws.send_json({"type": "select", "revision": 1, "fields": fields})
      snap = await ws.receive_json(timeout=2)
      assert snap["revision"] == 1
      assert not any(r["valid"] for r in snap["readings"].values())
      with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
        for topic in topics:
          msg = messaging.new_message(topic, valid=True)
          if topic == "carState":
            msg.carState.vEgo = 21.5
          sender.sendto(msg.to_bytes(), str(self.reader.relay_path))
      snap = await ws.receive_json(timeout=2)
      assert [snap["readings"][k]["value"] for k in fields] == [21.5, False, "green"]
      assert all(r["valid"] for r in snap["readings"].values())
      assert not self.reader.sockets
      assert [msgq_readers(topic) for topic in topics] == [15, 15, 15]
      await ws.send_json({"type": "select", "revision": 2, "fields": ["carState.brakePressed"]})
      snap = await ws.receive_json(timeout=2)
      assert set(snap["readings"]) == {"carState.brakePressed"}
      await ws.send_json({"type": "select", "revision": 3, "fields": ["sendcan"]})
      message = await ws.receive(timeout=2)
      assert message.type == WSMsgType.CLOSE
      assert message.data == WSCloseCode.POLICY_VIOLATION

    async with self.client.ws_connect(self.address + "/telemetry", headers=headers, ssl=self.fingerprint) as ws:
      assert (await ws.receive_json(timeout=2))["type"] == "catalog"
      await ws.send_json({"type": "select", "revision": 1, "fields": ["carState.vEgo"]})
      await ws.receive_json(timeout=2)
      assert not self.reader.sockets
      assert [msgq_readers(topic) for topic in topics] == [15, 15, 15]
      self.params.remove(TOKEN_HASH)
      async with asyncio.timeout(2):
        async for _ in ws:
          pass
    async with self.client.get(self.address + "/telemetry", headers=headers, ssl=self.fingerprint) as response:
      assert response.status == 401

  def test_expired_and_cancelled_pair_requests(self, local_server):
    local_server(self.expired_and_cancelled_pair_requests)

  async def expired_and_cancelled_pair_requests(self):
    code = self.request_pairing()
    self.pairing.expires = 0
    assert (await self.pair(code))[0] == 401
    self.params.put(PAIR_REQUEST, b"b" * 32)
    self.pairing.refresh()
    change = json.loads(self.params.get(PAIR_RESPONSE))
    self.params.remove(PAIR_REQUEST)
    assert (await self.pair(json.loads(change["qr"])["code"]))[0] == 401

  def test_toggle_controls_access_and_preserves_pairing(self, local_server):
    local_server(self.toggle_controls_access_and_preserves_pairing)

  async def toggle_controls_access_and_preserves_pairing(self):
    self.params.remove(ENABLED)
    self.params.put(PAIR_REQUEST, b"a" * 32)
    self.pairing.refresh()
    assert not self.params.get_bool(ENABLED)
    assert self.params.get(PAIR_RESPONSE) is None

    self.params.put_bool(ENABLED, True)
    _, paired = await self.pair(self.request_pairing())
    token_hash = self.params.get(TOKEN_HASH)
    auth = {"Authorization": "Bearer " + paired["token"]}
    async with self.client.ws_connect(self.address + "/telemetry", headers=auth, ssl=self.fingerprint) as ws:
      assert (await ws.receive_json(timeout=2))["type"] == "catalog"
      self.params.put_bool(ENABLED, False)
      assert (await ws.receive(timeout=2)).type == WSMsgType.CLOSE

    async with self.client.get(self.address + "/telemetry", headers=auth, ssl=self.fingerprint) as response:
      assert response.status == 503
    assert self.params.get(TOKEN_HASH) == token_hash

    self.params.put_bool(ENABLED, True)
    async with self.client.ws_connect(self.address + "/telemetry", headers=auth, ssl=self.fingerprint) as ws:
      assert (await ws.receive_json(timeout=2))["type"] == "catalog"

  def test_vehicle_can_decode(self, local_server):
    local_server(self.vehicle_can_decode)

  async def vehicle_can_decode(self):
    cp = car.CarParams.new_message(carName="i30")
    self.params.put("CarParamsPersistent", cp.to_bytes())
    _, paired = await self.pair(self.request_pairing())
    auth = {"Authorization": "Bearer " + paired["token"]}
    pub = messaging.pub_sock("can")
    key = "can.1.TRQI_VoltageStatus.SNR1_VIN"
    async with self.client.ws_connect(self.address + "/telemetry", headers=auth, ssl=self.fingerprint) as ws:
      catalog = await ws.receive_json(timeout=2)
      assert key in {field["key"] for field in catalog["fields"]}
      await ws.send_json({"type": "select", "revision": 1, "fields": [key]})
      assert not (await ws.receive_json(timeout=2))["readings"][key]["valid"]
      frame = messaging.new_message("can", size=1, valid=True, logMonoTime=boot_nanos())
      frame.can[0].address = 579
      frame.can[0].src = 1
      frame.can[0].dat = b"\xd0\x07\x00\x00\x00\x00\x00\x00"  # 2000 * 0.00125 V
      pub.send(frame.to_bytes())
      reading = (await ws.receive_json(timeout=2))["readings"][key]
      assert reading["valid"]
      assert reading["value"] == pytest.approx(2.5)
      assert reading["ageMs"] >= 0
      frame.clear_write_flag()
      frame.logMonoTime = boot_nanos()
      frame.valid = False
      pub.send(frame.to_bytes())
      assert not (await ws.receive_json(timeout=2))["readings"][key]["valid"]

  def test_can_decoder_skips_reader_backlog(self):
    class Backlog:
      def __init__(self, items):
        self.items = list(items)

      def receive(self, non_blocking=False):
        return self.items.pop(0) if self.items else None

    def batch(mono_time, raw):
      frame = messaging.new_message("can", size=1, valid=True, logMonoTime=mono_time)
      frame.can[0].address = 579
      frame.can[0].src = 1
      frame.can[0].dat = raw.to_bytes(2, "little") + bytes(6)
      return frame.to_bytes()

    key = "can.1.TRQI_VoltageStatus.SNR1_VIN"
    decoder = CanDecoder(profile_for(("i30", "")))
    decoder.select([key])
    stale = batch(decoder.start_ns - 1, 1000)
    sock = Backlog([stale] * 3000 + [batch(boot_nanos(), 2000)])
    reading = decoder.read([key], sock)[key]
    assert not sock.items
    assert reading["valid"]
    assert reading["value"] == pytest.approx(2.5)

  def test_catalog_covers_nested_cereal_fields(self):
    assert list(FIELDS)[:len(NAMED)] == [field.key for field in NAMED]
    for key in ("carControl.actuators.steer", "controlsState.lateralControlState.torqueState.p",
                "carState.cruiseState.speed", "longitudinalPlan.hasLead", "gpsLocationExternal.latitude"):
      assert key in FIELDS, key
    topics = {key.split(".", 1)[0] for key in FIELDS}
    assert not topics & {"qcomGnss", "ubloxGnss", "carParams", "roadEncodeIdx", "thumbnail"}
    assert all(len(PATHS[key].names) <= 3 for key in FIELDS)

    # The catalog with the i30's CAN signals stays inside the app's limits (2048 fields, 512 KB).
    catalog = list(FIELDS.values()) + [field.field for field in profile_for(("i30", "")).fields]
    assert len(catalog) <= 2048
    assert len(json.dumps({"type": "catalog", "version": 1, "rateHz": 5, "fields": [f._asdict() for f in catalog]})) < 512 * 1024

  def test_union_members_read_only_when_active(self):
    key = "controlsState.lateralControlState.torqueState.p"
    msg = messaging.new_message("controlsState")
    msg.controlsState.lateralControlState.init("pidState")
    assert read_path(msg.controlsState, PATHS[key]) is None
    msg.controlsState.lateralControlState.init("torqueState").p = 0.25
    assert read_path(msg.controlsState, PATHS[key]) == pytest.approx(0.25)

  def test_subscribes_only_with_free_reader_slots(self, tmp_path, monkeypatch):
    prefix = f"phone_telemetry_test_{tmp_path.name}"
    monkeypatch.setenv("OPENPILOT_PREFIX", prefix)
    monkeypatch.delenv("ZMQ", raising=False)
    queue = Path("/dev/shm") / prefix / "liveParameters"
    queue.parent.mkdir(parents=True, exist_ok=True)
    try:
      assert msgq_readers("liveDelay") == 0
      queue.write_bytes(struct.pack("<Q", MAX_EXISTING_READERS + 1) + bytes(64))
      assert msgq_readers("liveParameters") == MAX_EXISTING_READERS + 1
      reader = CerealReader(tmp_path)
      assert reader.socket("liveParameters", conflate=True) is None
      assert not reader.snapshot(["liveParameters.steerRatio"], 0, {})["liveParameters.steerRatio"]["valid"]
      assert not CanDecoder(profile_for(("i30", ""))).read([], None)
    finally:
      queue.unlink()
      queue.parent.rmdir()

  def test_relay_preserves_age_and_invalid_samples(self, tmp_path):
    reader = CerealReader(tmp_path)
    latest = {}
    fields = ["carState.vEgo"]
    now = time.monotonic_ns() // 1_000_000
    reader.snapshot(fields, now, latest)
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
      sender.sendto(b"truncated", str(reader.relay_path))
      msg = messaging.new_message("carState", valid=True, logMonoTime=now * 1_000_000)
      raw = msg.to_bytes()
      sender.sendto(raw, str(reader.relay_path))
      assert reader.snapshot(fields, now + 500, latest)[fields[0]] == {"value": 0.0, "valid": True, "ageMs": 500}
      sender.sendto(raw, str(reader.relay_path))
      assert reader.snapshot(fields, now + 1600, latest)[fields[0]] == {"value": None, "valid": False, "ageMs": 1600}
      invalid = messaging.new_message("carState", valid=False, logMonoTime=(now + 1800) * 1_000_000)
      sender.sendto(invalid.to_bytes(), str(reader.relay_path))
      assert not reader.snapshot(fields, now + 1800, latest)[fields[0]]["valid"]
    reader.snapshot([], now + 2000, {})
    assert not reader.relay_path.exists()

  def test_listens_without_bind_to_device_permission(self):
    class Unprivileged(socket.socket):
      # Like the comma user on the AGNOS 4.9 kernel, without CAP_NET_RAW.
      def setsockopt(self, level, option, value):
        if option == socket.SO_BINDTODEVICE:
          raise PermissionError(1, "Operation not permitted")
        super().setsockopt(level, option, value)

    with listen_socket("127.0.0.1", 0, factory=Unprivileged) as sock:
      assert sock.getsockname()[0] == "127.0.0.1"
    with listen_socket("127.0.0.1", 0) as taken:
      taken.listen()
      with pytest.raises(OSError):  # run() logs this and retries instead of exiting.
        listen_socket("127.0.0.1", taken.getsockname()[1], factory=Unprivileged)

  def test_catalog_fields_and_selection_bounds(self):
    for key, field in FIELDS.items():
      topic = key.split(".", 1)[0]
      value = read_path(getattr(messaging.new_message(topic), topic), PATHS[key])
      if value is None:
        assert PATHS[key].unions, key  # Only an inactive union member reads as missing.
        continue
      if field.kind == "NUMBER":
        assert isinstance(value, (float, int)) and not isinstance(value, bool), key
      if field.kind == "BOOLEAN":
        assert isinstance(value, bool), key
    for fields in ([], list(FIELDS)[:11], ["can"], ["carState.vEgo", "carState.vEgo"], [{"key": "carState.vEgo"}]):
      assert parse_selection(json.dumps({"type": "select", "revision": 1, "fields": fields})) is None
    assert parse_selection('{"type":"select","revision":true,"fields":["carState.vEgo"]}') is None

  def test_i30_profile_lists_every_seen_dbc_signal(self):
    from opendbc.can.parser import CANParser

    profile = profile_for(("i30", ""))
    signals = dbc_signals(profile.dbc)
    keys = [field.field.key for field in profile.fields]
    assert len(keys) == len(set(keys))
    assert keys[:len(I30_NAMED)] == [field.field.key for field in I30_NAMED]
    for bus, messages in I30_BUSES.items():
      for message in messages:
        assert signals[message], message
        for signal, *_ in signals[message]:
          assert f"can.{bus}.{message}.{signal}" in keys
      parser = CANParser(profile.dbc, [(name, 0) for name in messages], bus)
      for field in profile.fields:
        if field.bus == bus:
          assert field.signal in parser.vl[field.message], field
    assert display_decimals(0.00125) == 4 and display_decimals(0.25) == 2 and display_decimals(1) == 0

  def test_toyota_profiles_use_platform_dbc(self):
    from opendbc.can.parser import CANParser
    from openpilot.selfdrive.car.toyota.values import DBC

    for fingerprint, dbc_map in DBC.items():
      profile = profile_for(("toyota", fingerprint))
      assert profile.dbc == dbc_map["pt"]
      messages = sorted({field.message for field in profile.fields})
      CANParser(profile.dbc, [(name, 0) for name in messages], 0)

  def test_service_pairs_and_stops_cleanly(self, tmp_path, monkeypatch):
    # The real loop: create the identity, answer a pairing request, then stop when the toggle goes off.
    monkeypatch.setattr(server_module, "HOST", "127.0.0.1")
    monkeypatch.setattr(server_module, "PORT", 0)
    monkeypatch.setattr(server_module, "hotspot_ready", lambda: True)
    params = Params(str(tmp_path / "params"))
    params.put_bool(ENABLED, True)
    params.put_bool("IsOffroad", True)
    params.put(PAIR_REQUEST, b"b" * 32)

    async def check():
      service = asyncio.create_task(run(params, tmp_path / "missing" / "tls"))
      for _ in range(40):
        await asyncio.sleep(0.1)
        assert not service.done(), service.exception()
        if params.get(PAIR_RESPONSE):
          break
      qr = json.loads(params.get(PAIR_RESPONSE))["qr"]
      assert json.loads(qr)["code"]
      # A longer payload makes the code too dense for a phone camera at the size the comma draws it.
      assert len(qr) <= 256 and "certificate" not in json.loads(qr)
      params.put_bool(ENABLED, False)
      await asyncio.wait_for(service, 5)
    asyncio.run(check())
