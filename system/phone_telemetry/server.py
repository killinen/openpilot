import asyncio
import base64
import fcntl
import hashlib
import hmac
import json
import math
import os
import re
import secrets
import socket
import ssl
import struct
import subprocess
import tempfile
import time
from pathlib import Path

import capnp
from aiohttp import WSMsgType, web

from openpilot.common.swaglog import cloudlog
from openpilot.system.phone_telemetry.can_data import CanDecoder, car_identity, profile_for
from openpilot.system.phone_telemetry.catalog import FIELDS, PATHS

# Matches the NetworkManager hotspot configured by WifiManager::addTetheringConnection.
HOST = "192.168.43.1"
INTERFACE = "wlan0"
PORT = 8768
RATE_HZ = 5
MAX_FIELDS = 10
PAIRING_SECONDS = 120
ENABLED = "PhoneTelemetryEnabled"
PAIR_REQUEST = "PhoneTelemetryPairRequest"
PAIR_RESPONSE = "PhoneTelemetryPairResponse"
TOKEN_HASH = "PhoneTelemetryTokenHash"
WIRE_VERSION = 2
# MSGQ has 15 reader slots per topic. Subscribe only if at least three stay free after this reader.
MAX_EXISTING_READERS = 11
RELAY_TOPICS = frozenset({"carState", "controlsState", "deviceState"})

def offroad(params):
  return params.get_bool("IsOffroad") and not params.get_bool("IsOnroad")


def digest(token):
  return hashlib.sha256(token.encode("utf-8")).hexdigest().encode("ascii")


class Pairing:
  def __init__(self, params, fingerprint):
    self.params = params
    self.fingerprint = fingerprint
    self.request = None
    self.code = None
    self.expires = 0.0

  def refresh(self):
    request = self.params.get(PAIR_REQUEST) if self.params.get_bool(ENABLED) else None
    if not request or not offroad(self.params):
      self.request = self.code = None
      return
    if request == self.request or not re.fullmatch(rb"[0-9a-f]{32}", request):
      return
    self.request = request
    self.code = secrets.token_urlsafe(24)
    self.expires = time.monotonic() + PAIRING_SECONDS
    # The phone pins the certificate by this fingerprint during the TLS handshake. The certificate
    # itself stays out of the QR code: it would make the code too dense for a phone camera to read.
    self.respond(qr=json.dumps({
      "type": "openpilot-telemetry", "version": WIRE_VERSION, "host": HOST,
      "port": PORT, "fingerprint": self.fingerprint, "code": self.code,
    }, separators=(",", ":")))

  def respond(self, **result):
    self.params.put(PAIR_RESPONSE, json.dumps({"request": self.request.decode(), **result}))

  def redeem(self, code):
    if (not isinstance(code, str) or not re.fullmatch(r"[A-Za-z0-9_-]{32}", code) or not self.code
        or time.monotonic() >= self.expires or not self.params.get_bool(ENABLED) or not offroad(self.params)
        or self.params.get(PAIR_REQUEST) != self.request or not hmac.compare_digest(code, self.code)):
      return None
    self.code = None
    token = secrets.token_urlsafe(32)
    self.params.put(TOKEN_HASH, digest(token))
    self.respond(paired=True)
    return token


def parse_selection(message, catalog=FIELDS):
  try:
    value = json.loads(message)
  except (ValueError, RecursionError):
    return None
  if not isinstance(value, dict) or value.get("type") != "select":
    return None
  revision, fields = value.get("revision"), value.get("fields")
  if not isinstance(revision, int) or isinstance(revision, bool) or not 1 <= revision <= 2**31 - 1 or not isinstance(fields, list):
    return None
  if not 1 <= len(fields) <= MAX_FIELDS or any(not isinstance(key, str) or key not in catalog for key in fields):
    return None
  if len(set(fields)) != len(fields):
    return None
  return revision, fields


def msgq_readers(topic):
  """The number of reader slots a topic's MSGQ queue has handed out, or None if it can't be read."""
  if os.environ.get("ZMQ"):
    return 0
  prefix = os.environ.get("OPENPILOT_PREFIX")
  path = os.path.join("/dev/shm", prefix, topic) if prefix else os.path.join("/dev/shm", topic)
  try:
    with open(path, "rb") as queue:
      header = queue.read(8)
  except FileNotFoundError:
    return 0
  except OSError:
    return None
  return struct.unpack("<Q", header)[0] if len(header) == 8 else 0


def read_path(message, path):
  value = message
  unions = dict(path.unions)
  for depth, name in enumerate(path.names):
    if depth in unions and value.which() != unions[depth]:
      return None  # Another member of the union is active.
    value = getattr(value, name)
  return value


class CerealReader:
  def __init__(self, directory):
    self.sockets = {}
    self.relay_path = directory / "snapshots.sock"
    self.relay = None
    self.retry_relay_at = 0.0

  def close_relay(self):
    if self.relay is not None:
      self.relay.close()
      self.relay = None
      self.relay_path.unlink(missing_ok=True)

  def read_relay(self, topics, latest):
    from cereal import messaging

    if not topics:
      self.close_relay()
      return
    if self.relay is None:
      # run() owns the listener and its mode-0700 identity directory. A killed
      # service can leave a socket pathname behind.
      if time.monotonic() < self.retry_relay_at:
        return
      sock = None
      try:
        self.relay_path.unlink(missing_ok=True)
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        sock.setblocking(False)
        sock.bind(str(self.relay_path))
      except OSError as error:
        if sock is not None:
          sock.close()
        cloudlog.warning(f"phone telemetry: cannot open local relay: {error}")
        self.retry_relay_at = time.monotonic() + 5
        return
      self.relay = sock

    for _ in range(32):
      try:
        raw = self.relay.recv(256 * 1024)
      except BlockingIOError:
        break
      try:
        event = messaging.log_from_bytes(raw)
        topic = event.which()
      except (capnp.KjException, ValueError):
        continue
      if topic in topics:
        # The UI may repeat its last sample. Preserve the source timestamp so
        # duplicates and queued samples age out even if the publisher stops.
        latest[topic] = event, event.logMonoTime // 1_000_000

  def socket(self, topic, conflate):
    """A reused subscriber, or None while subscribing could exhaust the topic's reader slots."""
    from cereal import messaging

    if topic not in self.sockets:
      # MSGQ evicts every reader of a topic when a subscriber finds no free slot, and slots aren't
      # freed when a reader closes. Subscribe only with room to spare, and reuse the socket after that.
      readers = msgq_readers(topic)
      if readers is None or readers > MAX_EXISTING_READERS:
        return None
      self.sockets[topic] = messaging.sub_sock(topic, conflate=conflate)
    return self.sockets[topic]

  def snapshot(self, fields, now_ms, latest):
    from cereal import messaging

    topics = {key.split(".", 1)[0] for key in fields}
    self.read_relay(topics & RELAY_TOPICS, latest)
    for topic in topics - RELAY_TOPICS:
      sock = self.socket(topic, conflate=True)
      event = messaging.recv_one_or_none(sock) if sock is not None else None
      if event is not None:
        latest[topic] = event, now_ms

    readings = {}
    for key in fields:
      topic = key.split(".", 1)[0]
      event, received_ms = latest.get(topic, (None, now_ms))
      age = max(0, now_ms - received_ms)
      value = None
      valid = event is not None and event.valid and age <= 1500
      if valid:
        value = read_path(getattr(event, topic), PATHS[key])
        if value is None:
          valid = False
        elif FIELDS[key].kind == "STATUS":
          value = str(value)
        elif FIELDS[key].kind == "NUMBER" and not math.isfinite(value):
          value, valid = None, False
      readings[key] = {"value": value, "valid": valid, "ageMs": age}
    return readings


class TelemetryServer:
  def __init__(self, params, pairing, reader):
    self.params = params
    self.pairing = pairing
    self.reader = reader
    self.transport = None

  def app(self):
    app = web.Application(client_max_size=2048)
    app.add_routes([web.post("/pair", self.pair), web.get("/telemetry", self.stream)])
    return app

  async def pair(self, request):
    try:
      async with asyncio.timeout(2):
        body = await request.json()
    except (ValueError, RecursionError, TimeoutError):
      raise web.HTTPBadRequest() from None
    token = self.pairing.redeem(body.get("code")) if isinstance(body, dict) else None
    if not token:
      raise web.HTTPUnauthorized()
    if self.transport:
      self.transport.abort()
    return web.json_response({"token": token})

  async def stream(self, request):
    if not self.params.get_bool(ENABLED):
      raise web.HTTPServiceUnavailable()
    auth = request.headers.get("Authorization", "")
    if not re.fullmatch(r"Bearer [A-Za-z0-9_-]{43}", auth):
      raise web.HTTPUnauthorized()
    active_token = self.params.get(TOKEN_HASH)
    if not active_token or not hmac.compare_digest(digest(auth[7:]), active_token):
      raise web.HTTPUnauthorized()
    ws = web.WebSocketResponse(timeout=0.5, heartbeat=8, compress=False, max_msg_size=4096)
    if not ws.can_prepare(request).ok or request.transport is None:
      raise web.HTTPBadRequest()

    if self.transport:
      self.transport.abort()
      self.reader.close_relay()
    transport = self.transport = request.transport
    car_params = self.params.get("CarParams") or self.params.get("CarParamsPersistent")
    identity = car_identity(car_params)
    profile = profile_for(identity)
    decoder = CanDecoder(profile) if profile else None
    catalog = FIELDS.copy()
    if profile:
      catalog.update((field.field.key, field.field) for field in profile.fields)
    catalog_message = {"type": "catalog", "version": WIRE_VERSION, "rateHz": RATE_HZ,
                       "fields": [field._asdict() for field in catalog.values()]}
    latest = {}
    selection = (0, [], [])

    async def receive():
      nonlocal selection
      async for message in ws:
        chosen = parse_selection(message.data, catalog) if message.type == WSMsgType.TEXT else None
        if chosen is None or chosen[0] <= selection[0]:
          await ws.close(code=1008)
          return
        revision, keys = chosen
        can_fields = [key for key in keys if key not in FIELDS]
        fields = [key for key in keys if key in FIELDS]
        topics = {key.split(".", 1)[0] for key in fields}
        for topic in latest.keys() - topics:
          latest.pop(topic)
        if decoder:
          decoder.select(can_fields)
        selection = revision, fields, can_fields

    async def send():
      nonlocal car_params
      next_auth_check = 0.0
      while not ws.closed and self.transport is transport:
        await asyncio.sleep(1 / RATE_HZ)
        if self.transport is not transport:
          return
        now = time.monotonic()
        if now >= next_auth_check:
          if not self.params.get_bool(ENABLED) or self.params.get(TOKEN_HASH) != active_token:
            return
          current_car_params = self.params.get("CarParams") or self.params.get("CarParamsPersistent")
          if current_car_params != car_params:
            if car_identity(current_car_params) != identity:
              return  # Reconnect with a catalog for the new vehicle.
            car_params = current_car_params
          next_auth_check = now + 1
        revision, fields, can_fields = selection
        if not revision or transport.get_write_buffer_size() > 4096:
          continue
        now_ms = int(now * 1000)
        readings = self.reader.snapshot(fields, now_ms, latest)
        if can_fields:
          readings.update(decoder.read(can_fields, self.reader.socket("can", conflate=False)))
        async with asyncio.timeout(0.15):
          await ws.send_json({"type": "snapshot", "revision": revision,
                              "sourceMonotonicMs": now_ms, "readings": readings})

    try:
      await ws.prepare(request)
      async with asyncio.timeout(3):  # The i30 catalog lists every DBC signal seen on its buses.
        await ws.send_json(catalog_message)
      tasks = [asyncio.create_task(receive()), asyncio.create_task(send())]
      try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
      finally:
        for task in tasks:
          task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
    except (ConnectionError, TimeoutError):
      pass
    finally:
      if self.transport is transport:
        self.reader.close_relay()
        self.transport = None
      await ws.close()
    return ws


def tls_identity(directory):
  directory.mkdir(parents=True, exist_ok=True, mode=0o700)
  identity = directory / "identity.pem"
  if not identity.exists():
    with tempfile.TemporaryDirectory(dir=directory) as temp:
      key, cert = Path(temp) / "key.pem", Path(temp) / "cert.pem"
      subprocess.run(["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1",
                      "-nodes", "-days", "3650", "-subj", "/CN=openpilot telemetry", "-addext",
                      f"subjectAltName=IP:{HOST}", "-keyout", str(key), "-out", str(cert)],
                     check=True, capture_output=True, timeout=10)
      key.write_bytes(cert.read_bytes() + key.read_bytes())
      key.replace(identity)
  pem = identity.read_text().split("-----END CERTIFICATE-----", 1)[0] + "-----END CERTIFICATE-----\n"
  context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  context.minimum_version = ssl.TLSVersion.TLSv1_2
  context.load_cert_chain(identity)
  der = ssl.PEM_cert_to_DER_cert(pem)
  return context, hashlib.sha256(der).hexdigest(), base64.urlsafe_b64encode(der).decode("ascii")


def hotspot_ready():
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    try:
      request = struct.pack("256s", INTERFACE.encode())
      address = fcntl.ioctl(sock, 0x8915, request)[20:24]  # SIOCGIFADDR
      return socket.inet_ntoa(address) == HOST
    except OSError:
      return False


def listen_socket(host, port, factory=socket.socket):
  sock = factory(socket.AF_INET, socket.SOCK_STREAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
      # Needs CAP_NET_RAW on the 4.9 AGNOS kernel, which openpilot doesn't have. Binding to the
      # hotspot address is enough: only wlan0 holds it, and hotspot_ready() checks that.
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, INTERFACE.encode() + b"\0")
    except OSError:  # EPERM on the comma, ENODEV without wlan0.
      pass
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
    sock.bind((host, port))
  except BaseException:
    sock.close()
    raise
  return sock


async def run(params, directory):
  if not params.get_bool(ENABLED):
    return
  context, fingerprint, _ = tls_identity(directory)
  pairing = Pairing(params, fingerprint)
  server = TelemetryServer(params, pairing, CerealReader(directory))
  while params.get_bool(ENABLED):
    if hotspot_ready():
      try:
        sock = listen_socket(HOST, PORT)
      except OSError as error:
        # The hotspot can go down between the check and the bind, or the port can still be held.
        cloudlog.warning(f"phone telemetry: cannot listen on {HOST}:{PORT}: {error}")
        await asyncio.sleep(2)
        continue
      runner = web.AppRunner(server.app(), access_log=None, shutdown_timeout=0.5)
      try:
        await runner.setup()
        await web.SockSite(runner, sock, ssl_context=context, backlog=4).start()
        while params.get_bool(ENABLED) and hotspot_ready():
          pairing.refresh()
          await asyncio.sleep(0.5)
      finally:
        pairing.request = pairing.code = None
        if server.transport:
          server.transport.abort()
        # Cleanup stops the site, which still uses the socket, so close the socket afterwards.
        await runner.cleanup()
        server.reader.close_relay()
        sock.close()
    await asyncio.sleep(1)


def identity_directory():
  # /persist is mounted read-only on the comma.
  from openpilot.system.hardware import PC
  from openpilot.system.hardware.hw import Paths
  return Path(Paths.comma_home()) / "phone_telemetry" if PC else Path("/data/phone_telemetry")


def main():
  from openpilot.common.params import Params

  os.nice(10)
  cores = os.sched_getaffinity(0) - {3, 4}
  if cores:
    os.sched_setaffinity(0, cores)
  asyncio.run(run(Params(), identity_directory()))


if __name__ == "__main__":
  main()
