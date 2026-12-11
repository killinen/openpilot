import argparse
import hashlib
import fcntl
import json
import os
import signal
import sqlite3
from contextlib import closing
import socket
import subprocess
import threading
import time

import psutil
import requests

from openpilot.tools.teletyped import health, route_sender, ssh_key
from openpilot.common.params import Params
from openpilot.tools.teletyped.helper import (
  log,
  get_dongle_id,
  API_URL,
  POLL_INTERVAL,
  HEARTBEAT_INTERVAL,
  PERSIST_ROOT,
  KEY_PATH_PRIV,
  REMOTE_USER,
  REMOTE_HOST,
  REMOTE_PORT,
  LOCAL_PORT,
  POND_REMOTE_PORT,
  POND_LOCAL_PORT,
  PIDFILE,
  has_internet_connection,
  get_os_info,
  get_hardware_info,
  get_op_params_info,
  ensure_dns_config,
  get_cached_ip,
  maybe_refresh_cached_ip,
  build_auth_headers,
  http_get,
  http_post,
  capture_exception,
)

from openpilot.system.hardware import HARDWARE

VERBOSE = False
GUARDIAN_PROTOCOL_VERSION = 1

_running = True
_last_desired_tunnel_state: bool | None = None
_last_desired_tunnel_request: bool | dict[str, object] | None = None
_last_tunnel_config: dict[str, object] | None = None
_route_sender_stop_event: threading.Event | None = None
_route_sender_thread: threading.Thread | None = None
_heartbeat_stop_event: threading.Event | None = None
_missing_auth_warned = False

base_dir = os.path.dirname(os.path.realpath(__file__))
SSH_LOG_PATH = os.path.join(os.environ.get("TELETYPED_TUNNEL_DIR", "/tmp"), "reverse_ssh_tunnel.log")
TUNNEL_STARTING_TIMEOUT_SEC = 30
TUNNEL_CONNECT_WAIT_SEC = 12
TUNNEL_AUTH_SETTLE_SEC = 2.0
ERROR_LOG_DIR = os.environ.get("TELETYPED_ERROR_LOG_DIR", "/data/error_logs")
ERROR_LOG_STATE_FILE = "teletyped_error_logs.json"
ERROR_LOG_MAX_BYTES = int(os.environ.get("TELETYPED_ERROR_LOG_MAX_BYTES", str(5 * 1024 * 1024)))
_ERROR_LOG_EXTS = {".log", ".txt", ".json", ".jsonl"}
_ERROR_LOG_STATE_PATH: str | None = None
REVERSE_SSH_PROTOCOL_VERSION = 2

_SSH_ERROR_NEEDLES = (
  "permission denied",
  "authentication failed",
  "too many authentication failures",
  "no supported authentication methods available",
  "host key verification failed",
  "remote port forwarding failed",
  "cannot listen to port",
  "key_load_private",
  "identity file",
  "not accessible",
  "could not resolve hostname",
  "connection timed out",
  "connection refused",
  "kex_exchange_identification",
)


def _normalize_tunnel_request(request):
  if request is True:
    return {"reverse_tunnel_req": True, "pond_tunnel_req": False}
  if not isinstance(request, dict):
    return {"reverse_tunnel_req": False, "pond_tunnel_req": False}
  return {
    "reverse_tunnel_req": bool(request.get("reverse_tunnel_req")),
    "pond_tunnel_req": bool(request.get("pond_tunnel_req")),
  }


def _normalize_tunnel_config(config):
  if not isinstance(config, dict):
    return {
      "version": 1,
      "shell_remote_port": REMOTE_PORT,
      "pond_remote_port": POND_REMOTE_PORT,
    }

  version = config.get("version")
  shell_port = config.get("shell_remote_port")
  pond_port = config.get("pond_remote_port")
  valid = (
    isinstance(version, int)
    and not isinstance(version, bool)
    and version >= REVERSE_SSH_PROTOCOL_VERSION
    and isinstance(shell_port, int)
    and not isinstance(shell_port, bool)
    and 0 < shell_port < 65536
    and isinstance(pond_port, int)
    and not isinstance(pond_port, bool)
    and 0 < pond_port < 65536
    and shell_port != pond_port
  )
  if not valid:
    return {
      "version": 1,
      "shell_remote_port": REMOTE_PORT,
      "pond_remote_port": POND_REMOTE_PORT,
    }
  return {
    "version": version,
    "shell_remote_port": shell_port,
    "pond_remote_port": pond_port,
  }


def _requested_forwards(request, tunnel_config=None):
  requested = _normalize_tunnel_request(request)
  config = _normalize_tunnel_config(tunnel_config)
  forwards = []
  if requested["reverse_tunnel_req"]:
    forwards.append((config["shell_remote_port"], LOCAL_PORT))
  if requested["pond_tunnel_req"]:
    forwards.append((config["pond_remote_port"], POND_LOCAL_PORT))
  return forwards


def _forward_signature(forwards):
  return ",".join(f"{remote}:{local}" for remote, local in forwards)


def _get_params_memory():
  from openpilot.frogpilot.common.frogpilot_variables import params_memory

  return params_memory

def vprint(*args):
  if VERBOSE:
    message = " ".join(str(arg) for arg in args)
    log(message, "DEBUG")

def signal_handler(sig, frame):
  global _running
  log("🛑 Caught interrupt. Exiting cleanly...", "INFO")
  _running = False
  if _route_sender_stop_event is not None:
    _route_sender_stop_event.set()
  if _heartbeat_stop_event is not None:
    _heartbeat_stop_event.set()

def check_server(api_url, timeout=5, max_backoff=60):
  attempt = 0
  log(f"🌐 Waiting for {api_url} to become available...")

  while _running:
    try:
      r = http_get(f"{api_url}/health", timeout=timeout)
      if r.status_code == 200:
        log("✅ Server is reachable.")
        return True
      else:
        log(f"⚠️ Unexpected status: {r.status_code}", "WARN")
    except requests.exceptions.RequestException as e:
      log(f"🔌 Server unreachable: {e}", "WARN")

    backoff = min(2 ** attempt, max_backoff)
    log(f"⏳ Retrying in {backoff} seconds...")
    sleep_until = time.monotonic() + backoff
    while _running:
      health.progress("waiting_for_api")
      remaining = sleep_until - time.monotonic()
      if remaining <= 0:
        break
      time.sleep(min(1.0, remaining))
    attempt += 1

  log("🛑 Server availability wait interrupted by shutdown request.", "INFO")
  return False

def get_uptime_seconds():
  try:
    return max(0, int(time.time() - psutil.boot_time()))
  except Exception as e:
    vprint(f"⚠️ Failed to collect uptime info: {e}")
    return None

def fetch_ssh_request(device_id):
  url = f"{API_URL}/ssh-requests/{device_id}"
  headers = build_auth_headers()
  if not headers:
    return None
  try:
    response = http_get(url, headers=headers, timeout=5)
    if response.status_code == 200:
      data = response.json()
      if not isinstance(data, dict):
        raise ValueError("SSH request response must be an object")
      health.success("request")
      return data
    log(
      f"⚠️ Reverse SSH request rejected with status {response.status_code}; keeping the current tunnel configuration",
      "WARN",
    )
    return None
  except Exception as e:
    capture_exception(e)
    log(f"❌ Failed to fetch request: {e}", "ERROR")
    return None


def fetch_device_actions(device_id):
  url = f"{API_URL}/device-actions/{device_id}?status=recoverable"
  headers = build_auth_headers()
  if not headers:
    return []
  try:
    response = http_get(url, headers=headers, timeout=5)
    if response.status_code != 200:
      return []
    data = response.json()
    if isinstance(data, dict):
      return data.get("actions", [])
    if isinstance(data, list):
      return data
  except Exception as e:
    capture_exception(e)
    log(f"❌ Failed to fetch device actions: {e}", "ERROR")
  return []


def acknowledge_device_action(device_id, action_id, status, message=None, *, boot_id=None):
  url = f"{API_URL}/device-actions/{device_id}/ack"
  headers = build_auth_headers()
  if not headers:
    return False
  payload = {
    "action_id": action_id,
    "status": status,
  }
  if boot_id:
    payload["boot_id"] = boot_id
  if message:
    payload["message"] = str(message)[:512]
  try:
    response = http_post(url, headers=headers, json=payload, timeout=5)
    response.raise_for_status()
    return True
  except Exception as e:
    capture_exception(e)
    log(f"❌ Failed to acknowledge action {action_id}: {e}", "ERROR")
    return False


def _is_comma_three():
  try:
    device = str(HARDWARE.get_device_type()).lower()
    return device in {"tici", "tizi"}  # treat both comma three and three X as supported
  except Exception:
    return False


def _ensure_disable_power_down_default():
  """
  On first boot, default DisablePowerDown to True so auto shutdown stays off until user changes it.
  Only touches the param if it doesn't already exist to avoid clobbering user preference.
  """
  try:
    if not _is_comma_three():
      return

    params = Params()
    if params.get("DisablePowerDown") is None:
      params.put_bool("DisablePowerDown", True)
      _get_params_memory().put_bool("DisablePowerDown", True)
      log("Initialized DisablePowerDown to True (auto shutdown disabled by default)", "INFO")
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to initialize DisablePowerDown param: {e}", "WARN")


def _boot_id():
  with open("/proc/sys/kernel/random/boot_id") as file:
    return file.read().strip()


def _apply_device_action(kind, reason):
  if kind == "reboot":
    HARDWARE.reboot(reason=reason)
  elif kind == "check_update":
    _get_params_memory().put_bool("ManualUpdateInitiated", True)
    subprocess.run(["pkill", "-SIGUSR1", "-f", "system.updated.updated"], check=True)
  else:
    if not _is_comma_three():
      raise RuntimeError("DisablePowerDown is only supported on comma three hardware")
    disable = kind == "disable_power_down"
    _get_params_memory().put_bool("DisablePowerDown", disable)
    Params().put_bool("DisablePowerDown", disable)


def execute_device_actions(device_id):
  actions = [a for a in fetch_device_actions(device_id)
             if a.get("id") and a.get("action") in {"reboot", "check_update", "enable_power_down", "disable_power_down"}
             and (a.get("status") == "pending" or (a.get("status") == "acknowledged" and a.get("claim_boot_id")))]
  if not actions:
    return False
  directory = os.path.dirname(_resolve_error_log_state_path())
  with open(os.path.join(directory, "action_receipts.lock"), "a") as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return False
    return _execute_claims(device_id, actions, directory)


def _execute_claims(device_id, actions, directory):
  boot = _boot_id()
  with closing(sqlite3.connect(os.path.join(directory, "action_receipts.sqlite3"))) as db:
    db.execute("""CREATE TABLE IF NOT EXISTS receipts
               (id TEXT PRIMARY KEY, outcome TEXT, message TEXT, boot TEXT, attempted REAL)""")
    for action in actions:
      if not health.offroad():
        break
      action_id, kind = action["id"], action["action"]
      previous = db.execute("SELECT outcome,message,boot,attempted FROM receipts WHERE id=?", (action_id,)).fetchone()
      if kind == "reboot" and action.get("claim_boot_id") not in (None, boot):
        outcome, message = "completed", None
      elif previous and previous[0] in {"completed", "failed"}:
        outcome, message = previous[:2]
      else:
        if previous and previous[2] == boot and time.monotonic() - previous[3] < 60:
          return False  # Shutdown has been requested on this boot.
        if not acknowledge_device_action(device_id, action_id, "acknowledged", boot_id=boot):
          return False
        if not health.offroad():
          return False
        if kind == "reboot":
          with db:
            db.execute("INSERT OR REPLACE INTO receipts VALUES(?,?,?,?,?)",
                       (action_id, "rebooting", None, boot, time.monotonic()))
        try:
          log(f"Executing device action {kind} ({action_id})")
          _apply_device_action(kind, (action.get("metadata") or {}).get("reason"))
          if kind == "reboot":
            return True
          outcome, message = "completed", None
        except Exception as error:
          capture_exception(error)
          outcome, message = "failed", str(error)[:512]
        with db:
          db.execute("INSERT OR REPLACE INTO receipts VALUES(?,?,?,?,?)",
                     (action_id, outcome, message, boot, time.monotonic()))
      if not acknowledge_device_action(device_id, action_id, outcome, message, boot_id=boot):
        return False
      with db:
        db.execute("DELETE FROM receipts WHERE id=?", (action_id,))
    # Clean receipts whose final acknowledgement reached GCS but its reply
    # was lost. Keep all entries from this work snapshot available for retry.
    active = {a["id"] for a in actions}
    with db:
      for (saved_id,) in db.execute("SELECT id FROM receipts").fetchall():
        if saved_id not in active:
          db.execute("DELETE FROM receipts WHERE id=?", (saved_id,))
  return False


def _read_pidfile():
  if not os.path.isfile(PIDFILE):
    return None, None, None
  try:
    raw = open(PIDFILE).read().strip()
    if not raw:
      return None, None, None
    if raw.startswith("{"):
      data = json.loads(raw)
      pid = int(data.get("pid"))
      started_at = data.get("started_at")
      started_at = float(started_at) if started_at is not None else None
      forwards = data.get("forwards")
      if isinstance(forwards, list):
        forward_signature = _forward_signature(
          [
            (int(item.get("remote")), int(item.get("local")))
            for item in forwards
            if isinstance(item, dict)
            and item.get("remote") is not None
            and item.get("local") is not None
          ]
        )
      else:
        forward_signature = data.get("forward_signature")
      return pid, started_at, forward_signature
    return int(raw), None, None
  except Exception:
    return None, None, None


def _write_pidfile(pid: int, forwards) -> None:
  payload = {
    "pid": pid,
    "started_at": time.time(),
    "forward_signature": _forward_signature(forwards),
    "forwards": [
      {"remote": remote_port, "local": local_port}
      for remote_port, local_port in forwards
    ],
  }
  temporary = PIDFILE + ".tmp"
  with open(temporary, "w") as f:
    json.dump(payload, f)
  os.replace(temporary, PIDFILE)


def _read_ssh_log_tail(max_chars: int = 800) -> str | None:
  try:
    contents = open(SSH_LOG_PATH, encoding="utf-8", errors="replace").read().strip()
    if not contents:
      return None
    return contents[-max_chars:]
  except Exception:
    return None


def _ssh_log_error_detail() -> str | None:
  tail = _read_ssh_log_tail()
  if not tail:
    return None
  lower = tail.lower()
  if any(needle in lower for needle in _SSH_ERROR_NEEDLES):
    return tail
  return None


def _is_writable_dir(path: str) -> bool:
  try:
    os.makedirs(path, exist_ok=True)
    test_path = os.path.join(path, ".teletyped_write_test")
    with open(test_path, "w") as f:
      f.write("ok")
    os.remove(test_path)
    return True
  except OSError:
    return False


def _resolve_error_log_state_path() -> str:
  global _ERROR_LOG_STATE_PATH
  if _ERROR_LOG_STATE_PATH:
    return _ERROR_LOG_STATE_PATH

  candidates = [
    os.path.join(PERSIST_ROOT, "comma"),
    os.path.join(PERSIST_ROOT, "teletyped"),
    "/data/params/d/goranconnect_ssh",
    "/tmp/comma",
  ]
  if os.environ.get("TELETYPED_STATE_DIR"):
    candidates = [os.environ["TELETYPED_STATE_DIR"]]

  for base in candidates:
    path = os.path.join(base, ERROR_LOG_STATE_FILE)
    if os.path.exists(path):
      _ERROR_LOG_STATE_PATH = path
      return path

  for base in candidates:
    if _is_writable_dir(base):
      _ERROR_LOG_STATE_PATH = os.path.join(base, ERROR_LOG_STATE_FILE)
      return _ERROR_LOG_STATE_PATH

  _ERROR_LOG_STATE_PATH = os.path.join("/tmp", ERROR_LOG_STATE_FILE)
  return _ERROR_LOG_STATE_PATH


def _load_error_log_state() -> dict:
  path = _resolve_error_log_state_path()
  if not os.path.isfile(path):
    return {"files": {}}
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
    files = data.get("files") if isinstance(data, dict) else None
    return {"files": files if isinstance(files, dict) else {}}
  except Exception:
    return {"files": {}}


def _save_error_log_state(state: dict) -> None:
  path = _resolve_error_log_state_path()
  directory = os.path.dirname(path) or "."
  try:
    os.makedirs(directory, exist_ok=True)
    temp_path = f"{path}.tmp"
    with open(temp_path, "w", encoding="utf-8") as f:
      json.dump(state, f)
    os.replace(temp_path, path)
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to save error log state: {e}", "WARN")


def _list_error_logs() -> list[tuple[str, str]]:
  if not os.path.isdir(ERROR_LOG_DIR):
    return []
  entries = []
  try:
    for name in os.listdir(ERROR_LOG_DIR):
      path = os.path.join(ERROR_LOG_DIR, name)
      if not os.path.isfile(path):
        continue
      ext = os.path.splitext(name)[1].lower()
      if ext not in _ERROR_LOG_EXTS:
        continue
      entries.append((name, path))
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to list error logs: {e}", "WARN")
    return []
  entries.sort(key=lambda item: item[0])
  return entries


def _read_error_log_bytes(path: str) -> tuple[bytes, str, int] | None:
  try:
    with open(path, "rb") as f:
      data = f.read()
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to read error log {path}: {e}", "WARN")
    return None

  size = len(data)
  if ERROR_LOG_MAX_BYTES and size > ERROR_LOG_MAX_BYTES:
    log(f"⚠️ Skipping large error log ({size} bytes): {path}", "WARN")
    return None

  digest = hashlib.sha256(data).hexdigest()
  return data, digest, size


def _upload_error_log(headers: dict[str, str], device_id: str, name: str, data: bytes, digest: str) -> bool:
  url = f"{API_URL}/error-logs/upload"
  payload = {
    "device_id": device_id,
    "original_filename": name,
    "file_sha256": digest,
  }
  files = {"file": (name, data)}

  try:
    resp = http_post(url, headers=headers, data=payload, files=files, timeout=10)
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Error log upload failed ({name}): {e}", "WARN")
    return False

  if resp.status_code != 200:
    log(
      f"⚠️ Error log upload rejected ({name}) status={resp.status_code} body={resp.text.strip()[:200]}",
      "WARN",
    )
    return False

  log(f"📨 Uploaded error log {name}", "INFO")
  return True


def send_error_logs_on_startup(device_id: str) -> None:
  entries = _list_error_logs()
  if not entries:
    return

  headers = build_auth_headers()
  if not headers:
    log("⚠️ Skipping error log upload: missing device JWT", "WARN")
    return

  state = _load_error_log_state()
  seen = state.get("files") if isinstance(state, dict) else None
  if not isinstance(seen, dict):
    seen = {}

  updated = False
  for name, path in entries:
    result = _read_error_log_bytes(path)
    if result is None:
      continue
    data, digest, size = result
    prev = seen.get(name, {})
    if isinstance(prev, dict) and prev.get("sha256") == digest and prev.get("size") == size:
      continue

    if _upload_error_log(headers, device_id, name, data, digest):
      seen[name] = {"sha256": digest, "size": size}
      updated = True

  if updated:
    _save_error_log_state({"files": seen})


def _is_expected_ssh_process(proc: psutil.Process) -> bool:
  try:
    cmdline = proc.cmdline()
  except Exception:
    return False
  if not cmdline:
    return False
  expected_remote = f"{REMOTE_USER}@{REMOTE_HOST}"
  return expected_remote in cmdline and "-R" in cmdline


def _get_tunnel_process():
  pid, _started_at, _pidfile_forward_signature = _read_pidfile()
  if pid is None:
    return None
  try:
    proc = psutil.Process(pid)
  except Exception:
    return None
  if not _is_expected_ssh_process(proc):
    return None
  return proc


def _resolve_remote_ips(host: str):
  ips = set()
  try:
    for _family, _socktype, _proto, _canonname, sockaddr in socket.getaddrinfo(host, 22):
      if sockaddr and len(sockaddr) >= 2:
        ips.add(sockaddr[0])
  except Exception:
    pass
  cached = get_cached_ip(host)
  if cached:
    ips.add(cached)
  return ips


def _has_established_ssh_connection(proc: psutil.Process) -> bool:
  try:
    remote_ips = _resolve_remote_ips(REMOTE_HOST)
    connections = proc.connections(kind="inet")
    for conn in connections:
      raddr = conn.raddr
      if not raddr:
        continue
      try:
        rip = raddr.ip
        rport = raddr.port
      except Exception:
        rip = raddr[0]
        rport = raddr[1]
      if rport != 22:
        continue
      if remote_ips and rip not in remote_ips:
        continue
      if conn.status == psutil.CONN_ESTABLISHED:
        return True
  except Exception:
    return False
  return False


def start_tunnel(forwards):
  log("🚀 Starting tunnel...")

  if not forwards:
    return False, "No tunnel forwards requested"

  desired_signature = _forward_signature(forwards)

  existing_proc = _get_tunnel_process()
  if existing_proc is not None:
    _existing_pid, _started_at, existing_signature = _read_pidfile()
    if existing_signature == desired_signature:
      log(f"Tunnel already running with PID {existing_proc.pid}")
      return True, None
    log("Tunnel forwarding changed; restarting tunnel", "INFO")
    stop_tunnel()
  if os.path.isfile(PIDFILE):
    try:
      os.remove(PIDFILE)
    except Exception:
      pass

  # Ensure the local key exists; tunnel auth depends on KEY_PATH_PRIV even if key upload was skipped.
  try:
    ssh_key.ensure_local_keypair()
  except Exception:
    pass
  if not os.path.exists(KEY_PATH_PRIV):
    detail = f"Missing SSH private key at {KEY_PATH_PRIV}"
    log(f"❌ {detail}", "ERROR")
    return False, detail

  mapping = ", ".join(
    f"{remote_port}->localhost:{local_port}" for remote_port, local_port in forwards
  )
  log(f"🔁 Mapping remote ports {mapping}")

  connect_ip = None
  try:
    connect_ip = get_cached_ip(REMOTE_HOST)
    # Opportunistically refresh cache; if DNS is broken this will fall back to existing cached IP.
    connect_ip = maybe_refresh_cached_ip(REMOTE_HOST, 22) or connect_ip
  except Exception:
    pass

  known_hosts = os.environ.get("TELETYPED_KNOWN_HOSTS")
  cmd = [
    "ssh",
    *(["-F", "/dev/null"] if known_hosts else []),
    "-i", KEY_PATH_PRIV,
    "-o", "IdentitiesOnly=yes",
    "-o", f"UserKnownHostsFile={known_hosts or '/dev/null'}",
    "-o", f"StrictHostKeyChecking={'yes' if known_hosts else 'no'}",
    "-o", f"HostKeyAlias={REMOTE_HOST}",
    "-o", "BatchMode=yes",
    "-o", "PasswordAuthentication=no",
    "-o", "KbdInteractiveAuthentication=no",
    "-o", "NumberOfPasswordPrompts=0",
    "-o", "ExitOnForwardFailure=yes",
    "-o", "ServerAliveInterval=30",
    "-o", "ServerAliveCountMax=3",
    "-o", "TCPKeepAlive=yes",
    "-o", "ConnectTimeout=10",
    "-o", "LogLevel=ERROR",
    *([] if not connect_ip else ["-o", f"HostName={connect_ip}"]),
  ]
  for remote_port, local_port in forwards:
    cmd.extend(["-R", f"{remote_port}:localhost:{local_port}"])
  cmd.extend(["-N", f"{REMOTE_USER}@{REMOTE_HOST}"])

  try:
    with open(SSH_LOG_PATH, "w") as log_fp:
      proc = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=log_fp,
        stderr=log_fp,
      )

    _write_pidfile(proc.pid, forwards)

    # Wait briefly for an established TCP connection or a fast failure.
    started_mono = time.monotonic()
    deadline = time.monotonic() + TUNNEL_CONNECT_WAIT_SEC
    while time.monotonic() < deadline:
      rc = proc.poll()
      if rc is not None:
        detail = _read_ssh_log_tail()
        log(f"❌ Tunnel failed to start (exit={rc})", "ERROR")
        try:
          os.remove(PIDFILE)
        except Exception:
          pass
        return False, detail or f"ssh exited with status {rc}"

      # Some ssh failures show up in stderr before the process exits; catch and surface them.
      log_detail = _ssh_log_error_detail()
      if log_detail:
        log("❌ Tunnel failed to start (ssh error in log)", "ERROR")
        try:
          proc.terminate()
        except Exception:
          pass
        try:
          os.remove(PIDFILE)
        except Exception:
          pass
        return False, log_detail

      try:
        ps_proc = psutil.Process(proc.pid)
        if _has_established_ssh_connection(ps_proc):
          # TCP connect can happen before auth/forward setup; wait a moment to avoid false "connected".
          if (time.monotonic() - started_mono) >= TUNNEL_AUTH_SETTLE_SEC:
            log(f"Tunnel started with PID {proc.pid}")
            return True, None
      except Exception:
        pass

      time.sleep(0.2)

    log(f"Tunnel process started with PID {proc.pid} (still connecting)", "INFO")
    return True, None
  except Exception as e:
    capture_exception(e)
    log(f"❌ Failed to start tunnel: {e}", "ERROR")
    return False, str(e)

def stop_tunnel():
  log("🛑 Stopping tunnel...")
  if os.path.isfile(PIDFILE):
    try:
      proc = _get_tunnel_process()
      if proc is not None:
        proc.terminate()
        try:
          proc.wait(timeout=3)
        except psutil.TimeoutExpired:
          proc.kill()
          proc.wait(timeout=2)
        log("Tunnel stopped")
      else:
        log("PID file found but process not running", "WARN")
    except Exception as e:
      capture_exception(e)
      log(f"Error stopping tunnel: {e}", "ERROR")
    finally:
      try:
        os.remove(PIDFILE)
      except FileNotFoundError:
        pass
  else:
    log("No tunnel PID file found. Is it running?", "WARN")

def get_current_tunnel_status():
  proc = _get_tunnel_process()
  if proc is not None:
    log_detail = _ssh_log_error_detail()
    if log_detail:
      return "error"

    connected = _has_established_ssh_connection(proc)
    _pid, started_at, _pidfile_forward_signature = _read_pidfile()
    if connected and started_at and (time.time() - started_at) < TUNNEL_AUTH_SETTLE_SEC:
      return "starting"
    return "connected" if connected else "starting"
  if os.path.isfile(PIDFILE):
    try:
      os.remove(PIDFILE)
    except Exception:
      pass
  return "stopped"

def _read_tunnel_pid():
  proc = _get_tunnel_process()
  return proc.pid if proc is not None else None

def send_heartbeat(device_id, tunnel_status):
  global _missing_auth_warned
  internet_ok = has_internet_connection()
  if not internet_ok:
    return

  if not tunnel_status:
    tunnel_status = get_current_tunnel_status()

  url = f"{API_URL}/heartbeat"
  headers = build_auth_headers()
  if not headers:
    if not _missing_auth_warned:
      log(
        "⚠️ Skipping heartbeat: missing device JWT (registration private key not found?)",
        "WARN",
      )
      _missing_auth_warned = True
    return
  else:
    _missing_auth_warned = False

  auth_info = {
    "device_jwt": "X-Device-JWT" in headers,
  }

  payload = {
    "device_id": device_id,
    "status": "online",
    "tunnel_status": tunnel_status,
    "reverse_tunnel_requested": _last_desired_tunnel_state,
    "reverse_ssh_protocol_version": REVERSE_SSH_PROTOCOL_VERSION,
    "internet_up": internet_ok,
  }

  try:
    payload["boot_id"] = _boot_id()
  except OSError:
    pass

  pid = _read_tunnel_pid()
  if pid is not None:
    payload.setdefault("details", {})["pid"] = pid

  # ===== NEW: hardware + OS details =====
  try:
    hw = get_hardware_info()
    osinfo = get_os_info()

    det = payload.setdefault("details", {})
    uptime_seconds = get_uptime_seconds()
    if uptime_seconds is not None:
      det["uptime_seconds"] = uptime_seconds

    # flattened for easy querying on the server
    det["hardware_type"]   = hw.get("type")
    det["hardware_model"]  = hw.get("model")
    det["hardware_name"]   = hw.get("name")
    det["os_platform"]     = osinfo.get("platform")
    det["os_version"]      = osinfo.get("version")
    det["os_display"]      = osinfo.get("display")
    det["os_base"]         = (osinfo.get("extras") or {}).get("base_os")
    det["os_build"]        = (osinfo.get("extras") or {}).get("build")

    # ===== NEW: OP params straight from Params =====
    opinfo = get_op_params_info()
    # Flatten for easy querying
    if "version" in opinfo:
      det["op_version"] = opinfo["version"]
    if "git_branch" in opinfo:
      det["git_branch"] = opinfo["git_branch"]
    if "git_commit" in opinfo:
      det["git_commit"] = opinfo["git_commit"]
    if "update_available" in opinfo:
      det["update_available"] = opinfo["update_available"]
    if "last_update_time" in opinfo:
      det["last_update_time"] = opinfo["last_update_time"]
    if "update_failed_count" in opinfo:
      det["update_failed_count"] = opinfo["update_failed_count"]
    if "update_exception" in opinfo:
      det["update_exception"] = opinfo["update_exception"]
    if "disable_power_down" in opinfo:
      det["disable_power_down"] = opinfo["disable_power_down"]

    # keep full objects too (if you prefer nested access)
    det["hardware"] = hw
    det["os"] = osinfo
    det["openpilot"] = opinfo
    det["local_ssh_port"] = LOCAL_PORT
    det["pond_local_port"] = POND_LOCAL_PORT
  except Exception as e:
    vprint(f"⚠️ Failed to collect HW/OS info: {e}")
  # =====================================

  try:
    resp = http_post(url, headers=headers, json=payload, timeout=5)
    if resp.status_code != 200:
      log(
        f"⚠️ Heartbeat rejected (status={resp.status_code}) auth={auth_info} device_id={device_id} response={resp.text.strip()[:200]}",
        "WARN",
      )
    else:
      health.success("heartbeat")
    vprint("💓 Heartbeat sent")
  except requests.RequestException as e:
    log(
      f"⚠️ Heartbeat failed: {e} auth={auth_info} device_id={device_id}",
      "WARN",
    )

def report_status(device_id, status, detail=None):
  url = f"{API_URL}/update-ssh-status"
  headers = build_auth_headers()
  if not headers:
    return
  payload = {"device_id": device_id, "status": status}
  if detail:
    payload["detail"] = str(detail)[:2000]
  try:
    http_post(url, headers=headers, json=payload, timeout=5)
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to report status: {e}", "WARN")

def reverse_ssh_step(device_id, last_reported_status):
  global _last_desired_tunnel_state, _last_desired_tunnel_request, _last_tunnel_config
  data = fetch_ssh_request(device_id)
  if data is None:
    # On fetch failure, keep previous desired state to avoid tearing down a working tunnel
    desired = _last_desired_tunnel_request
    tunnel_config = _last_tunnel_config
    if desired is None:
      # A newly started worker has no authority to interpret a failed fetch as
      # a request to stop an already established recovery tunnel.
      return get_current_tunnel_status()
  else:
    desired = data.get("request", _last_desired_tunnel_request)
    tunnel_config = data.get("tunnel_config")
    _last_desired_tunnel_request = desired
    _last_tunnel_config = tunnel_config
  remote_status = data.get("status") if isinstance(data, dict) else None
  current_status = get_current_tunnel_status()
  requested_forwards = _requested_forwards(desired, tunnel_config)
  desired_signature = _forward_signature(requested_forwards)
  _pid, _started_at, current_signature = _read_pidfile()

  vprint(f"🧭 Desired: {desired} | Current status: {current_status}")

  should_be_running = bool(requested_forwards)
  _last_desired_tunnel_state = should_be_running

  error_detail = None
  if should_be_running and current_status == "stopped":
    ok, error_detail = start_tunnel(requested_forwards)
    current_status = get_current_tunnel_status() if ok else "error"
  elif should_be_running and current_signature != desired_signature:
    stop_tunnel()
    ok, error_detail = start_tunnel(requested_forwards)
    current_status = get_current_tunnel_status() if ok else "error"
  elif not should_be_running and current_status != "stopped":
    stop_tunnel()
    current_status = get_current_tunnel_status()

  if should_be_running and current_status == "error" and error_detail is None:
    error_detail = _ssh_log_error_detail() or "SSH tunnel error (see client log)"
    try:
      stop_tunnel()
    except Exception:
      pass

  if should_be_running and current_status == "starting":
    _pid, started_at, _pidfile_forward_signature = _read_pidfile()
    if started_at and (time.time() - started_at) > TUNNEL_STARTING_TIMEOUT_SEC:
      error_detail = _read_ssh_log_tail() or (
        f"SSH tunnel stuck in 'starting' for >{TUNNEL_STARTING_TIMEOUT_SEC}s"
      )
      try:
        stop_tunnel()
      except Exception:
        pass
      current_status = "error"

  # If the server is still showing the request-phase "pending" but we already know the tunnel
  # is connected/stopped/error, proactively sync the status even if our local status didn't change
  # (e.g., teletyped restarted while the tunnel was already up).
  if should_be_running and remote_status == "pending" and current_status in {"connected", "error", "stopped"}:
    if current_status == "error" and not error_detail:
      error_detail = _ssh_log_error_detail()
    if current_status == "error":
      report_status(device_id, "error", detail=error_detail or "SSH tunnel error (see client log)")
    else:
      report_status(device_id, current_status)
  elif current_status != last_reported_status:
    if current_status == "error" and not error_detail:
      error_detail = _ssh_log_error_detail()
    if error_detail:
      report_status(device_id, "error", detail=error_detail)
    else:
      report_status(device_id, current_status)

  return current_status

def _start_route_sender(device_id):
  global _route_sender_stop_event, _route_sender_thread
  _route_sender_stop_event = threading.Event()
  _route_sender_thread = threading.Thread(
    target=route_sender.run_route_sender,
    args=(_route_sender_stop_event, device_id),
    name="route_sender_thread",
    daemon=True,
  )
  _route_sender_thread.start()
  log("📦 Route sender thread started", "INFO")

def _stop_route_sender():
  global _route_sender_stop_event, _route_sender_thread
  if _route_sender_stop_event is not None:
    _route_sender_stop_event.set()
  if _route_sender_thread is not None and _route_sender_thread.is_alive():
    _route_sender_thread.join(timeout=10)
    if _route_sender_thread.is_alive():
      log("⚠️ Route sender thread did not shut down cleanly", "WARN")
    else:
      log("📦 Route sender thread stopped", "INFO")
  _route_sender_stop_event = None
  _route_sender_thread = None

def _run_heartbeats(stop_event: threading.Event, device_id: str, tunnel_state: dict[str, str]) -> None:
  while _running and not stop_event.is_set():
    started_at = time.monotonic()
    interval = HEARTBEAT_INTERVAL
    try:
      if has_internet_connection():
        # Use the main loop's latest status; probing the tunnel here can block
        # on DNS and would defeat keeping heartbeats independent of SSH.
        send_heartbeat(device_id, tunnel_state["status"])
      else:
        interval = 60
    except Exception as e:
      capture_exception(e)
      log(f"Heartbeat worker failed: {e}", "ERROR")
    if stop_event.wait(max(0, interval - (time.monotonic() - started_at))):
      break


def guardian_preflight():
  """Non-destructive local checks, executed as the installed worker account."""
  if get_dongle_id() in {"", "UNKNOWN_DEVICE"} or not build_auth_headers().get("X-Device-JWT"):
    raise RuntimeError("worker account cannot sign a device JWT; check registration identity permissions")
  with open(KEY_PATH_PRIV + ".pub") as f:
    expected = f.read().split()[:2]
  result = subprocess.run(["ssh-keygen", "-y", "-P", "", "-f", KEY_PATH_PRIV],
                          capture_output=True, text=True, check=True, timeout=10)
  if len(expected) != 2 or result.stdout.split()[:2] != expected:
    raise RuntimeError("local tunnel private/public keys do not match")


def _send_startup_error_logs(device_id):
  try:
    send_error_logs_on_startup(device_id)
  except Exception as e:
    capture_exception(e)
    log(f"⚠️ Failed to send error logs on startup: {e}", "WARN")


def _main():
  global _heartbeat_stop_event
  ssh_failures = 0
  ROUTE_BACKOFF_BASE = 10
  ROUTE_BACKOFF_MAX = 300

  signal.signal(signal.SIGINT, signal_handler)
  signal.signal(signal.SIGTERM, signal_handler)
  health.progress("startup")

  device_id = get_dongle_id()
  if not device_id:
    log("❌ No device ID found; exiting teletyped", "ERROR")
    return

  _ensure_disable_power_down_default()

  while _running and not has_internet_connection():
    health.progress("offline")
    log("Waiting for internet connection...", "WARN")
    time.sleep(60)

  ensure_dns_config()
  if not check_server(API_URL):
    return

  _heartbeat_stop_event = threading.Event()
  # The main loop fills in the actual tunnel status after startup work finishes.
  tunnel_state = {"status": "unknown"}
  heartbeat_thread = threading.Thread(
    target=_run_heartbeats,
    args=(_heartbeat_stop_event, device_id, tunnel_state),
    name="heartbeat_thread",
    daemon=True,
  )
  heartbeat_thread.start()
  startup_upload_thread = threading.Thread(target=_send_startup_error_logs, args=(device_id,), name="startup_error_logs", daemon=True)
  startup_upload_thread.start()
  try:
    key_uploaded = ssh_key.send_ssh_key_if_needed()
    if not key_uploaded:
      log("⚠️ SSH key upload skipped or failed; continuing without remote key registration.", "WARN")
    _start_route_sender(device_id)

    next_action_poll = 0.0
    last_ssh_time = time.monotonic()
    tunnel_state["status"] = get_current_tunnel_status()
    last_key_attempt = time.monotonic()

    while _running:
      health.progress()
      now = time.monotonic()

      if not has_internet_connection():
        time.sleep(60)
        continue

      ssh_poll_interval = POLL_INTERVAL
      if ssh_failures:
        ssh_poll_interval = min(ROUTE_BACKOFF_BASE * (2 ** min(ssh_failures, 5)), ROUTE_BACKOFF_MAX)
      if now - last_ssh_time >= ssh_poll_interval:
        try:
          tunnel_state["status"] = reverse_ssh_step(device_id, tunnel_state["status"])
          health.report(tunnel_status=tunnel_state["status"], local_ssh_port=LOCAL_PORT)
          ssh_failures = 0
        except Exception as e:
          ssh_failures += 1
          capture_exception(e)
          log(f"❌ reverse_ssh_step() failed: {e}", "ERROR")
        last_ssh_time = now

      # Persistent recovery SSH may run without manager or onroad. Preserve
      # the legacy offroad restriction for reboot/update/power-policy actions.
      if now >= next_action_poll and health.offroad():
        try:
          execute_device_actions(device_id)
        except (OSError, sqlite3.Error) as error:
          capture_exception(error)
          log(f"Device action receipt unavailable: {error}", "WARN")
        next_action_poll = time.monotonic() + POLL_INTERVAL

      if (not key_uploaded) and (now - last_key_attempt >= 300):
        key_uploaded = ssh_key.send_ssh_key_if_needed()
        if key_uploaded:
          log("SSH key upload succeeded after retry.")
        last_key_attempt = now

      time.sleep(1)
  finally:
    _heartbeat_stop_event.set()
    heartbeat_thread.join(timeout=10)
    if heartbeat_thread.is_alive():
      log("Heartbeat worker is finishing its current request after stop was requested", "WARN")
    _heartbeat_stop_event = None
    _stop_route_sender()
    startup_upload_thread.join(timeout=1)


def main():
  try:
    _main()
  finally:
    # Also release a legacy tunnel if startup fails before heartbeat creation.
    stop_tunnel()

if __name__ == "__main__":
  parser = argparse.ArgumentParser()
  parser.add_argument("--verbose", action="store_true", help="Enable verbose output")
  args = parser.parse_args()

  VERBOSE = args.verbose
  try:
    main()
  except Exception as e:
    capture_exception(e)
    log(f"Uncaught exception in teletyped: {e}", "CRITICAL")
    raise
