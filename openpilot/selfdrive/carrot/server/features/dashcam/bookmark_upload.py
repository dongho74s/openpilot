"""The minutes around the moments the driver bookmarked with three taps (selfdrive/carrot/bookmarks.py): sent by themselves
when the driver chose so (BookmarkUpload), else offered on the logs page.

One bookmark is five minutes before to one after, qcamera and rlog, about 80 MB. What arrived is written into its file, so a
connection that breaks or a comma that is switched off costs a minute of it, not all."""
from __future__ import annotations

import asyncio
from collections.abc import Callable
import logging
import os
import threading
import time
from typing import Any

from aiohttp import web

from openpilot.selfdrive.carrot import bookmarks

from ...config import DASHCAM_ROOT
from ...services import road_map
from ...services.params import get_param_value
from . import upload, upload_jobs
from .catalog import QCAMERA_UPLOAD_NAMES, RLOG_SOURCE_NAMES, route_creation_key, segment_file_summary
from .paths import route_name, segment_dir, segment_index

LOG = logging.getLogger(__name__)

OPEN = (bookmarks.WAITING, bookmarks.HELD)
OFF, WIFI, ALWAYS = 0, 1, 2
WAIT_S = 5.0
OFF_WAIT_S = 30.0       # when nothing goes by itself
SETTLE_S = 15.0         # after the last file of a drive that has ended: loggerd closes it
NETWORK_S = 60.0        # the kind of network is asked again after this, or when the way to the Internet changes
RETRY_S = (30.0, 60.0, 300.0, 900.0, 1800.0)
TRIES = len(RETRY_S) + 1
_lock = threading.Lock()     # what is in a file is read and written back under it
_unwritten: dict[str, dict] = {}     # what a full disk did not take: true all the same, or it would be sent again and again


def mode() -> int:
  """Only what the menu offers. Anything else, or a setting that cannot be read now, must not send by itself."""
  try:
    value = int(get_param_value("BookmarkUpload", 0) or 0)
  except Exception:
    return OFF
  return value if value in (WIFI, ALWAYS) else OFF


def merged(bookmark: str) -> dict | None:
  record = bookmarks.read(bookmark)
  return record and {**record, **_unwritten.get(bookmark, {})}


def find(bookmark: str) -> dict | None:
  """One that is neither sent nor put away."""
  record = merged(bookmark)
  return record if record and record["state"] in OPEN else None


def every(found: list[tuple]) -> list[dict]:
  return [{**record, **_unwritten.get(record["id"], {})} for record in bookmarks.read_all(found=found)]


def of_drive(route: str) -> list[dict]:
  return every([item for item in bookmarks.names() if item[0] == route])


def save(record: dict) -> bool:
  """With _lock held. Whether it is on the disk."""
  try:
    bookmarks.write(record)
    _unwritten.pop(record["id"], None)
    return True
  except OSError as e:
    if record["id"] not in _unwritten:
      LOG.warning("bookmark %s could not be written: %s", record["id"], e)
    _unwritten[record["id"]] = {key: record[key] for key in ("state", "tries", "sent")}
    return False


def write_again() -> None:
  """The disk may have room again. After a restart only what is on it counts."""
  with _lock:
    for bookmark, values in list(_unwritten.items()):
      if (record := bookmarks.read(bookmark)) is not None:
        save({**record, **values})


def change(bookmark: str, **values: Any) -> bool | None:
  """Whether it is on the disk. None: it was sent or put away before."""
  with _lock:
    record = find(bookmark)
    return None if record is None else save({**record, **values})


def refused(record: dict) -> bool:
  """"Don't send" that is not on the disk: it holds until the next start only."""
  return record["state"] == bookmarks.DISMISSED and record["id"] in _unwritten


def put_away(bookmark: str) -> bool | None:
  """"Don't send", also once more when it could not be written. The answer is that of change()."""
  with _lock:
    record = merged(bookmark)
    if record is None or record["state"] not in OPEN and not refused(record):
      return None
    return save({**record, "state": bookmarks.DISMISSED})


def recording(route: str) -> bool:
  return bool(get_param_value("IsOnroad", False)) and str(get_param_value("CurrentRoute", "") or "") == route


class Logs:
  """The minutes on the comma now, each looked into once. OSError: they, or that one, cannot be read, which says nothing about a
  bookmark: it stays as it is until the next look."""
  def __init__(self):
    self.names = {name for name in os.listdir(DASHCAM_ROOT) if bookmarks.SEGMENT.match(name)}
    if not self.names:
      raise FileNotFoundError("the disk with the logs is not there yet")
    self._files: dict[str, dict[str, os.stat_result]] = {}

  def files(self, segment: str) -> dict[str, os.stat_result]:
    if segment not in self.names:
      return {}
    if segment not in self._files:
      with os.scandir(os.path.join(DASHCAM_ROOT, segment)) as entries:
        self._files[segment] = {entry.name: entry.stat() for entry in entries}
    return self._files[segment]

  def has(self, segment: str, names: tuple[str, ...]) -> bool:
    files = self.files(segment)
    return any(name in files and files[name].st_size > 0 for name in names)

  def locked(self, segment: str) -> bool:
    """loggerd has not closed it: it still writes, or the power was cut."""
    return any(name.endswith(".lock") for name in self.files(segment))

  def complete(self, segment: str) -> bool:
    return not self.locked(segment) and self.has(segment, RLOG_SOURCE_NAMES)


def ready(record: dict, logs: Logs) -> bool:
  """The minute after it is in the log, or the drive ended before that. One that is still locked is waited for until a later
  drive has begun: nothing writes it any more then. Not by the time of day: the clock may have been wrong."""
  segment = record["segment"]
  route, index = route_name(segment), segment_index(segment)
  if recording(route):
    return logs.complete(f"{route}--{index + bookmarks.AFTER}")
  last = [f"{route}--{i}" for i in range(index, index + bookmarks.AFTER + 1)]
  if any(logs.locked(name) for name in last) and \
     not any(route_creation_key(route_name(name)) > route_creation_key(route) for name in logs.names):
    return False
  newest = max((file.st_mtime for name in last for file in logs.files(name).values()), default=0.0)
  return not 0 <= time.time() - newest < SETTLE_S  # noqa: TID251 -- file times are wall-clock time


def unsent(record: dict, records: list[dict], logs: Logs) -> list[str]:
  """Those with a finished log: one cut off by a power loss stays locked for good and is left out. Without what went before, also
  with another bookmark of the drive a little earlier; the bookmarked minute itself always goes."""
  gone = {segment for other in records if other["id"] != record["id"] for segment in other["sent"]} - {record["segment"]}
  return [segment for segment in bookmarks.around(record["segment"])
          if segment not in gone and segment not in record["sent"] and logs.complete(segment)]


def reason(record: dict, segments: list[str], records: list[dict], logs: Logs) -> dict[str, str]:
  """The note that goes with the log. It has one moment, also when its minute went before; other bookmarks whose minute goes
  along are named in words."""
  also = [f"{segment_index(other['segment'])}번 {other['offset']:.0f}초" for other in records
          if other["id"] != record["id"] and other["state"] in OPEN and other["segment"] in segments]
  text = "화면에서 북마크한 순간" + (f" (같이 북마크한 순간: {', '.join(also)})" if also else "")
  if record["segment"] in segments and not logs.has(record["segment"], QCAMERA_UPLOAD_NAMES):
    text += " (북마크한 구간에 영상 없음)"
  return upload.upload_reason_meta({"text": text, "at": {key: record[key] for key in ("segment", "offset", "epoch")}}, [record["segment"]])


def settle(records: list[dict], logs: Logs) -> None:
  """All of it has gone, whichever way it went. Without the bookmarked minute itself that is not so; one that a power loss cut
  off never will."""
  for record in records:
    try:
      if record["state"] not in OPEN or not ready(record, logs) or unsent(record, records, logs):
        continue
      if record["segment"] in record["sent"]:
        change(record["id"], state=bookmarks.SENT)
      elif logs.locked(record["segment"]):
        change(record["id"], state=bookmarks.DISMISSED)
    except OSError:
      continue


def drop(bookmark: str) -> None:
  with _lock:
    if bookmarks.remove(bookmark):
      _unwritten.pop(bookmark, None)


def forget(found: list[tuple], logs: Logs) -> None:
  """Those whose log is gone, by their names alone: however many there are."""
  for route, index, _, bookmark in found:
    if (segment := f"{route}--{index}") in logs.names:
      continue
    try:
      os.lstat(os.path.join(DASHCAM_ROOT, segment))
    except FileNotFoundError:
      drop(bookmark)
    except OSError:
      continue


def clear(records: list[dict], logs: Logs) -> None:
  """Those that are done with. One stays while what it sent may spare another one of the drive."""
  wanted = {route_name(record["segment"]) for record in records if record["state"] in OPEN and record["segment"] in logs.names}
  for record in records:
    route = route_name(record["segment"])
    if record["state"] not in OPEN and route not in wanted and not recording(route):
      drop(record["id"])


class Uploader:
  def __init__(self):
    self.next_try: dict[str, float] = {}     # bookmark -> monotonic time
    self.known: tuple[str, Any, float] = ("none", None, -NETWORK_S)     # the kind of network, its route, when that was asked
    self.turn = -1       # which portion of the bookmarks is looked at

  def connection(self) -> tuple[str, Any]:
    """"wifi" (free), "metered" (a hotspot that says that it costs money), "mobile" (the SIM) or "none", and the route it is
    true of."""
    route, now = road_map.route(), time.monotonic()
    if route is None:
      return "none", None
    kind, known, asked = self.known
    if route != known or now - asked >= NETWORK_S:
      device, network = road_map.connection()
      if device != route[0] or road_map.route() != route:      # it changes right now: the kind may be that of another one
        return "none", None
      kind = "wifi" if network == "guessed" else network
      self.known = kind, route, now
    return kind, route

  def look(self) -> tuple[dict, Logs, tuple[str, Any]] | None:
    """The bookmark to send now, the logs it was found with, and the connection. Off the event loop."""
    found = bookmarks.names()
    if not found:
      return None
    try:
      logs = Logs()
    except OSError:
      return None
    forget(found, logs)
    parts = bookmarks.portions(found)
    self.turn += 1
    records = every(parts[self.turn % len(parts)])
    settle(records, logs)
    clear(records, logs)
    wanted = mode()
    if wanted == OFF:
      return None
    for record in records:
      if record["state"] != bookmarks.WAITING or time.monotonic() < self.next_try.get(record["id"], 0.0) or record["segment"] not in logs.names:
        continue
      try:
        if not ready(record, logs) or not unsent(record, records, logs):      # sent, or no minute of it has a log
          continue
      except OSError:
        continue
      connection = self.connection()
      if connection[0] == "none" or wanted == WIFI and connection[0] != "wifi":
        return None
      return record, logs, connection
    return None

  def may_go_on(self) -> bool:
    """While it is being sent: the setting, and the network behind the same route, may have changed."""
    wanted = mode()
    return wanted == ALWAYS or wanted == WIFI and self.connection()[0] == "wifi"

  async def run(self) -> None:
    while True:
      wait = WAIT_S
      try:
        await asyncio.to_thread(write_again)
        found = await asyncio.to_thread(self.look) if upload_jobs.running_job() is None else None
        if found is not None:
          await self.send(*found)
        if mode() == OFF:
          wait = OFF_WAIT_S
      except Exception:
        LOG.exception("bookmark upload")
      await asyncio.sleep(wait)

  async def send(self, record: dict, logs: Logs, connection: tuple[str, Any]) -> None:
    kind, route = connection

    def stay() -> bool:
      # From Wi-Fi not on to mobile data when the car drives off, nor when the driver takes the setting back: looked at before
      # the first request, every file, every new try and every megabyte.
      wanted = mode()
      return wanted == ALWAYS or wanted == WIFI and kind == "wifi" and road_map.route() == route
    started = start(record["id"], logs, (bookmarks.WAITING,), stay, concurrency=1)     # one minute at a time: the car may be driving
    if started is None:
      return
    job, task = started
    while not task.done():
      await asyncio.wait({task}, timeout=WAIT_S)
      await asyncio.to_thread(write_again)
      upload_jobs.expire_stale_jobs()
      if not task.done() and not job.get("paused") and not await asyncio.to_thread(self.may_go_on):
        upload_jobs.pause_job(job)
    if job["status"] == "failed":
      tries = record["tries"] + 1
      self.next_try[record["id"]] = time.monotonic() + RETRY_S[min(tries, len(RETRY_S)) - 1]
      await asyncio.to_thread(change, record["id"], tries=tries, **({"state": bookmarks.HELD} if tries >= TRIES else {}))


def start(bookmark: str, logs: Logs, states: tuple[str, ...] = OPEN, stay: Callable[[], bool] | None = None,
          **options: Any) -> tuple[dict, asyncio.Task] | None:
  """In one go on the event loop, from what the bookmarks say now: "Don't send" for this one or another one of the drive, another
  setting and another upload either came before, or find the job and stop it."""
  record = find(bookmark)
  if record is None or record["state"] not in states or upload_jobs.running_job() is not None or stay is not None and not stay():
    return None
  records = of_drive(route_name(record["segment"]))
  segments = unsent(record, records, logs)
  if not segments:
    return None
  job = upload_jobs.create_job(segments, reason_meta=reason(record, segments, records, logs), stay=stay, **options)
  job["bookmark"] = bookmark
  return job, upload_jobs.start_job(job)


def arrived(segment: str) -> None:
  """Another way to send the same minutes counts too: "Send this scene", or the whole drive."""
  with _lock:
    for record in every(bookmarks.near(segment, bookmarks.names())):
      if record["state"] in OPEN and segment not in record["sent"]:
        save({**record, "sent": [*record["sent"], segment]})


def ended(job: dict) -> None:
  try:
    logs = Logs()
    for route in {route_name(segment) for segment in job["segments"]}:
      settle(of_drive(route), logs)
  except OSError:
    pass      # the next look does it
  if job.get("bookmark") and job["status"] == "canceled" and not job.get("paused"):
    change(job["bookmark"], state=bookmarks.HELD)      # stopped by hand: not again by itself


def offers(uploader: Uploader) -> dict:
  """For the logs page: what is bookmarked and not sent, with the reason. Not what is going out now or in a moment. The newest
  first; the older ones come up as those are dealt with."""
  out: list[dict] = []
  try:
    logs = Logs()
  except OSError:
    return {"ok": True, "bookmarks": out}
  wanted, running, connection = mode(), upload_jobs.running_job(), ""
  for part in bookmarks.portions(bookmarks.names()):
    if len(out) >= bookmarks.READ_MAX:
      break
    records = every(part)
    for record in reversed(records):
      if record["state"] not in OPEN and not refused(record) or record["segment"] not in logs.names:
        continue
      try:
        segments = unsent(record, records, logs) if ready(record, logs) else []
      except OSError:
        continue
      going = running is not None and (running.get("bookmark") == record["id"] or set(segments) <= set(running["segments"]))
      if not segments or going and not refused(record):
        continue
      connection = connection or uploader.connection()[0]
      if refused(record):
        why = "unsaved"
      elif record["state"] == bookmarks.HELD:
        why = "failed" if record["tries"] >= TRIES else "stopped"
      elif wanted == OFF:
        why = "off"
      elif connection == "none":
        why = "offline"
      elif wanted == WIFI and connection != "wifi":
        why = "wifi"
      elif record["tries"]:
        why = "failed"
      else:
        continue
      size = 0
      for segment in segments:
        try:
          size += sum(int(item.get("size") or 0) for item in segment_file_summary(segment_dir(segment)))
        except (OSError, web.HTTPException):
          continue
      out.append({"id": record["id"], "route": route_name(record["segment"]), "segment": record["segment"], "epoch": record["epoch"],
                  "segments": segments, "minutes": len(segments), "bytes": size, "why": why, "mobile": connection == "mobile"})
  return {"ok": True, "bookmarks": out}


UPLOADER = Uploader()


async def api_bookmarks(request: web.Request) -> web.Response:
  return web.json_response(await asyncio.to_thread(offers, UPLOADER))


async def _bookmark(request: web.Request) -> str:
  try:
    body = await request.json()
  except ValueError:
    body = None
  bookmark = body.get("id") if isinstance(body, dict) else None
  return bookmark if isinstance(bookmark, str) else ""


async def api_bookmark_send(request: web.Request) -> web.Response:
  """What the driver asks for goes over the connection there is, whatever the setting says."""
  bookmark = await _bookmark(request)

  def look() -> tuple[bool | None, Logs | None]:
    record = find(bookmark)
    if record is None:
      return None, None
    logs = Logs()
    return ready(record, logs), logs
  try:
    finished, logs = await asyncio.to_thread(look)
    if finished is False:
      return web.json_response({"ok": False, "error": "still recording"}, status=409)
    started = start(bookmark, logs) if finished else None      # nothing is waited for after this
  except OSError:
    return web.json_response({"ok": False, "error": "log cannot be read", "error_code": "BOOKMARK_LOG_UNREADABLE"}, status=503)
  if started is not None:
    return web.json_response({"ok": True, "job_id": started[0]["id"], "status": started[0]["status"], "segments": started[0]["segments"]})
  if find(bookmark) is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  running = upload_jobs.running_job()
  if running:
    return web.json_response({"ok": False, "error": "upload already running", "job_id": running["id"],
                              "job": upload_jobs.snapshot(running)}, status=409)
  return web.json_response({"ok": False, "error": "no finished log"}, status=409)


async def api_bookmark_dismiss(request: web.Request) -> web.Response:
  bookmark = await _bookmark(request)
  written = await asyncio.to_thread(put_away, bookmark)
  if written is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  for job in list(upload_jobs.jobs().values()):
    if job["status"] == "running" and job.get("bookmark") == bookmark:
      upload_jobs.cancel_job(job["id"])
  if not written:
    return web.json_response({"ok": False, "error": "not written", "error_code": "BOOKMARK_NOT_SAVED"}, status=507)
  return web.json_response({"ok": True})


async def _running(app: web.Application):
  upload_jobs.on_arrived.append(arrived)
  upload_jobs.on_ended.append(ended)
  task = asyncio.create_task(UPLOADER.run())
  yield
  task.cancel()
  await asyncio.gather(task, return_exceptions=True)
  upload_jobs.on_arrived.remove(arrived)
  upload_jobs.on_ended.remove(ended)


def register(app: web.Application) -> None:
  app.cleanup_ctx.append(_running)
  app.router.add_get("/api/dashcam/bookmarks", api_bookmarks)
  app.router.add_post("/api/dashcam/bookmarks/send", api_bookmark_send)
  app.router.add_post("/api/dashcam/bookmarks/dismiss", api_bookmark_dismiss)
