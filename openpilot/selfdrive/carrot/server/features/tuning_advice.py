"""Carrot web: tuning advice from the last drive (openpilot/selfdrive/carrot/tuning_advice/).

The analysis runs as its own low-priority process (runner.py) a minute after a new drive ends with the comma still on
(permanent power), or when the card's button asks for it. Automatic runs are parked-only (2026-12-16): they never
start with the ignition on, and an automatic run is stopped when the ignition comes on, so its CPU/memory never
competes with driving. A manual button run is never blocked or stopped by the ignition. Whether a run was automatic
is persisted next to the runner's lock (with its pid), so a runner that survives a carrot_server restart is still
recognised as automatic -- and a manual one is still left alone.
"""
from __future__ import annotations

import asyncio
import os
import signal
import subprocess
import sys
import time
from typing import Any

from aiohttp import web

from openpilot.selfdrive.carrot.tuning_advice import runner
from openpilot.selfdrive.carrot.tuning_advice.advise import CANDIDATES
from openpilot.selfdrive.carrot.tuning_advice.extract import REALDATA, list_routes
from openpilot.system.manager.parked import state_after as _state_after, web_allowed as _web_allowed

from ..config import CARROT_STATE_DIR
from ..services.params import HAS_PARAMS, Params, get_param_values

LOOP_INTERVAL = 2.0
AUTO_CHECK_INTERVAL = 30.0      # looking for a new drive
PARKED_BEFORE_START = 60.0      # seconds offroad before a new drive is analysed on its own
RUN_TIMEOUT = 60 * 60
TUNED_PARAMS = tuple(sorted({c[0] for c in CANDIDATES} | {"LateralTorqueCustom", "LatJerkMax"}))
LOG_NAME = "tuning_advice.log"
AUTO_STARTED_NAME = "tuning_advice_auto_started.json"   # {"auto_started": bool, "pid": int | None, "started_at": epoch}


def _path(name: str) -> str:
  return os.path.join(CARROT_STATE_DIR, name)


def _params() -> Any | None:
  return Params() if HAS_PARAMS and Params is not None else None


def _parked(params: Any | None) -> bool:
  """True only when the manager's state from the last 0.8 s says the car is off or parked in P with the ignition on
  (system/manager/parked.py; without it, IsOnroad must read as an explicit False), and IsEngaged is not True.
  Params.get returns None for a value it cannot read (get_bool would turn that into False), and that is not parked."""
  if params is None:
    return False
  try:
    return _web_allowed(params.get("IsOnroad") is False) and params.get("IsEngaged") is not True
  except Exception:
    return False


def _bool(params: Any | None, key: str) -> bool:
  if params is None:
    return False
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def _target_route(onroad: bool) -> str | None:
  """The newest finished drive: while driving the newest route is the one being recorded."""
  routes = list(list_routes(REALDATA))
  if onroad:
    routes = routes[1:]
  return routes[0] if routes else None


class Job:
  """The one analysis process. The runner holds a lock file with its pid, so a runner left over from before a
  carrot_server restart still counts as running and can still be stopped."""
  def __init__(self):
    self.proc: subprocess.Popen | None = None
    self.started = 0.0
    self.offroad_since: float | None = None
    self.last_onroad: bool | None = None
    self.auto_tried: str | None = None   # newest route an automatic run already started for (per ignition state)
    self.auto_started = False            # the running analysis was started automatically (parked-only)
    self.next_check = 0.0

  def own_running(self) -> bool:
    return self.proc is not None and self.proc.poll() is None

  def other_pid(self) -> int | None:
    """pid of a runner this server did not start, verified to be that runner (None if unknown)."""
    return None if self.own_running() else runner.lock_holder(CARROT_STATE_DIR)

  def running(self) -> bool:
    return self.own_running() or runner.lock_held(CARROT_STATE_DIR)

  def _write_auto_marker(self, auto: bool, pid: int | None) -> None:
    try:
      os.makedirs(CARROT_STATE_DIR, exist_ok=True)
      runner.write_json(_path(AUTO_STARTED_NAME),
                        {"auto_started": bool(auto), "pid": pid, "started_at": int(time.time())})
    except Exception:
      pass   # the in-memory flag still governs this server; an unwritable state dir surfaces at the log open

  def clear_auto_marker(self) -> None:
    try:
      if os.path.exists(_path(AUTO_STARTED_NAME)):
        os.remove(_path(AUTO_STARTED_NAME))
    except OSError:
      pass

  def is_auto_started(self) -> bool:
    """The running analysis was started automatically, including by a previous server process. The persisted
    marker only counts for the runner it names: a stale marker must not condemn a later manual runner, and a
    finished own process must not either. A marker without a pid was written just before spawning (the server
    died before filling the pid in), so a runner holding the lock then is that spawn."""
    if self.auto_started and (self.own_running() or self.proc is None):
      return True
    marker = runner.read_json(_path(AUTO_STARTED_NAME), {})
    if not isinstance(marker, dict) or marker.get("auto_started") is not True:
      return False
    pid = marker.get("pid")
    if pid is None:
      return True
    holder = self.proc.pid if self.own_running() and self.proc is not None else self.other_pid()
    return holder == pid   # holder unknown yet: not proven automatic; the next tick re-checks

  def elapsed(self) -> float:
    if self.own_running():
      return time.monotonic() - self.started
    started = runner.read_json(_path(runner.STATUS_NAME), {}).get("started_at")
    return time.time() - started if isinstance(started, (int, float)) else 0.0

  def start(self, auto: bool = False) -> bool:
    if self.running():
      return False
    self.auto_started = auto
    os.makedirs(CARROT_STATE_DIR, exist_ok=True)
    # Persist the intent before spawning: it survives this server dying during
    # or just after the spawn, and a manual start replaces a stale automatic
    # marker before its runner exists. (start() is synchronous, so tick()
    # cannot observe the marker in between.) The pid is filled in right after.
    self._write_auto_marker(auto, None)
    env = dict(os.environ, CARROT_TUNING_ADVICE_PROCESS="1")
    log = open(_path(LOG_NAME), "w", encoding="utf-8")
    try:
      self.proc = subprocess.Popen([sys.executable, "-m", "openpilot.selfdrive.carrot.tuning_advice.runner",
                                    "--state-dir", CARROT_STATE_DIR],
                                   stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    except BaseException:
      self.auto_started = False
      self.clear_auto_marker()
      raise
    finally:
      log.close()
    self._write_auto_marker(auto, self.proc.pid)
    self.started = time.monotonic()
    return True

  def stop(self) -> None:
    pid = self.proc.pid if self.own_running() else self.other_pid()
    if pid is None:
      return
    for sig, wait in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
      try:
        os.killpg(pid, sig)          # the runner leads its own session (start_new_session)
      except ProcessLookupError:
        break
      except Exception:
        try:
          os.kill(pid, sig)
        except Exception:
          break
      deadline = time.monotonic() + wait
      while time.monotonic() < deadline and self.running():
        time.sleep(0.05)
      if not self.running():
        break
    status = runner.read_json(_path(runner.STATUS_NAME), {})
    if status.get("state") == "running":
      runner.write_json(_path(runner.STATUS_NAME), dict(status, state="interrupted", step="stopped", updated_at=int(time.time())))
    if not self.running():
      # Only clear once it is really gone: a failed stop must stay recognisable
      # as automatic so the next tick tries again.
      self.auto_started = False
      self.clear_auto_marker()


JOB = Job()


def needs_run(result: dict | None, target: str | None) -> bool:
  return target is not None and (result is None or result.get("newest_route") != target)


def read_result() -> dict | None:
  result = runner.read_json(_path(runner.RESULT_NAME), None)
  return result if isinstance(result, dict) and result.get("version") == runner.VERSION else None


def build_payload(params: Any | None = None) -> dict[str, Any]:
  result = read_result()
  status = runner.read_json(_path(runner.STATUS_NAME), {})
  running = JOB.running()
  if not running and status.get("state") == "running":
    status = dict(status, state="interrupted")   # the process died without saying so
  onroad = _bool(params, "IsOnroad")
  target = _target_route(onroad)
  current = {}
  try:
    current = get_param_values(list(TUNED_PARAMS), {})
  except Exception:
    pass
  return {
    "ok": True,
    "onroad": onroad,
    "can_apply": _parked(params),   # off, or stopped in P with the ignition on, and not engaged
    "running": running,
    "auto_started": running and JOB.is_auto_started(),
    "status": status,
    "result": result,
    "newest_route": target,
    "needs_run": needs_run(result, target),
    "can_run": not running,
    "current": current,
  }


async def api_status(_request: web.Request) -> web.Response:
  return web.json_response(build_payload(_params()))


async def api_run(_request: web.Request) -> web.Response:
  params = _params()
  JOB.start()   # with the ignition on the runner analyses the drive before this one and paces itself
  return web.json_response(build_payload(params))


def tick(params: Any | None, now: float) -> None:
  """One pass of the loop: a minute after the ignition goes off, analyse the newest finished drive if it has no
  advice yet (one automatic run per drive; the card's button runs it again, ignition on or off). Automatic runs
  never start or continue with the ignition on; a manual run is left alone. Any run is stopped after an hour."""
  onroad = _bool(params, "IsOnroad")
  if onroad != JOB.last_onroad:
    JOB.last_onroad = onroad
    JOB.auto_tried = None          # a run put off is tried again after the ignition changes
  if not JOB.running():
    JOB.auto_started = False       # nothing running: no marker may condemn a later manual runner
    JOB.clear_auto_marker()
  if onroad:
    JOB.offroad_since = None
    if JOB.running() and JOB.is_auto_started():
      JOB.stop()                   # parked-only: hand the CPU back to driving; retried once parked again
      JOB.auto_started = False
    elif JOB.running() and JOB.elapsed() > RUN_TIMEOUT:
      JOB.stop()
    return
  if JOB.offroad_since is None:
    JOB.offroad_since = now
  if JOB.running():
    if JOB.elapsed() > RUN_TIMEOUT:
      JOB.stop()
    return
  if params is None or now - JOB.offroad_since < PARKED_BEFORE_START or now < JOB.next_check:
    return
  JOB.next_check = now + AUTO_CHECK_INTERVAL
  target = _target_route(False)
  if needs_run(read_result(), target) and JOB.auto_tried != target:
    JOB.auto_tried = target
    JOB.start(auto=True)


async def tuning_advice_loop(app: web.Application) -> None:
  while True:
    try:
      tick(app.get("params"), time.monotonic())
    except asyncio.CancelledError:
      raise
    except Exception:
      pass
    await asyncio.sleep(LOOP_INTERVAL)


async def _still_parked(params: Any | None, wait_s: float = 1.3) -> bool:
  """Right before the write: a manager state written after this point must still allow it, so neither a gear change
  the last state did not show yet nor a failed state write can let the setting change after leaving P (the manager
  rewrites its state every 0.5 s). Without any manager state the explicit offroad flag decides (_parked)."""
  t0 = time.monotonic()
  while True:
    state = _state_after(t0)
    if state is not None:
      return (state.get("missing") or bool(state.get("allowed"))) and _parked(params)
    if time.monotonic() - t0 >= wait_s:
      return False
    await asyncio.sleep(0.1)


async def api_apply(request: web.Request) -> web.Response:
  """Write the recommended value: parked only, only the current recommendation, only while it is about the newest drive.
  The check is here, right before the write, not only in the browser (the ignition may come on while the confirm
  dialog is open)."""
  try:
    body = await request.json()
  except Exception:
    return web.json_response({"ok": False, "error": "invalid json"}, status=400)
  params = _params()
  if not _parked(params):
    return web.json_response({"ok": False, "error": "stop in P (or turn the ignition off) first"}, status=409)
  result = read_result()
  rec = (result or {}).get("recommendation") or {}
  name = body.get("name") if isinstance(body, dict) else None
  value = body.get("value") if isinstance(body, dict) else None
  if rec.get("status") != "change" or name != rec.get("param") or value != rec.get("to"):
    return web.json_response({"ok": False, "error": "that is not the current recommendation"}, status=409)
  if JOB.running() or needs_run(result, _target_route(_bool(params, "IsOnroad"))):   # in P: the drive being recorded is not one
    return web.json_response({"ok": False, "error": "the newest drive is not analysed yet"}, status=409)
  from ..services.param_changes import append_param_change
  from ..services.params import set_param_value
  from ..services.settings import get_settings_cached
  try:
    setting = get_settings_cached()[2].get(name)
  except Exception:
    setting = None
  previous = get_param_values([name], {name: None}).get(name)
  if not await _still_parked(params):   # again right before the write, confirmed by a newer manager state
    return web.json_response({"ok": False, "error": "stop in P (or turn the ignition off) first"}, status=409)
  try:
    set_param_value(name, int(value), setting)
  except Exception as e:
    return web.json_response({"ok": False, "error": str(e)}, status=500)
  if previous != value:
    append_param_change(name, previous, int(value), source="tuning_advice", engaged=False)
  return web.json_response(build_payload(params))


def register(app: web.Application) -> None:
  app.router.add_get("/api/tuning_advice", api_status)
  app.router.add_post("/api/tuning_advice/run", api_run)
  app.router.add_post("/api/tuning_advice/apply", api_apply)
