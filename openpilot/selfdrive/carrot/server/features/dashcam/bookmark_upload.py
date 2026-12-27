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
from .catalog import route_creation_key, segment_file_summary, segment_is_complete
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
  """Only what the menu offers. Anything else must not send by itself."""
  value = get_param_value("BookmarkUpload", 0)
  try:
    return next((wanted for wanted in (WIFI, ALWAYS) if int(value or 0) == wanted), OFF)
  except (TypeError, ValueError, OverflowError):
    return OFF


def find(bookmark: str) -> dict | None:
  """One that is neither sent nor put away."""
  record = bookmarks.read(bookmark)
  record = record and {**record, **_unwritten.get(bookmark, {})}
  return record if record and record["state"] in OPEN else None


def every(near: str | None = None) -> list[dict]:
  return [{**record, **_unwritten.get(record["id"], {})} for record in bookmarks.read_all(near=near)]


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


def recording(route: str) -> bool:
  return bool(get_param_value("IsOnroad", False)) and str(get_param_value("CurrentRoute", "") or "") == route


def present(segments: list[str]) -> list[str]:
  return [segment for segment in segments if os.path.isdir(os.path.join(DASHCAM_ROOT, segment))]


def logs() -> set[str]:
  """The minutes on the comma. None at all: the disk with them is not there yet, which says nothing about a bookmark."""
  try:
    return {name for name in os.listdir(DASHCAM_ROOT) if bookmarks.SEGMENT.match(name)}
  except OSError:
    return set()


def locked(segment: str) -> bool:
  """loggerd has not closed it: it still writes, or the power was cut."""
  try:
    return any(name.endswith(".lock") for name in os.listdir(os.path.join(DASHCAM_ROOT, segment)))
  except OSError:
    return False


def ready(record: dict) -> bool:
  """The minute after it is in the log, or the drive ended before that. One that is still locked is waited for until a later
  drive has begun: nothing writes it any more then. Not by the time of day: the clock may have been wrong."""
  segment = record["segment"]
  route, index = route_name(segment), segment_index(segment)
  if recording(route):
    return segment_is_complete(f"{route}--{index + bookmarks.AFTER}")
  last = present([f"{route}--{i}" for i in range(index, index + bookmarks.AFTER + 1)])
  if any(locked(name) for name in last) and \
     not any(route_creation_key(route_name(name)) > route_creation_key(route) for name in logs()):
    return False
  newest = 0.0
  for name in last:
    try:
      newest = max(newest, *(entry.stat().st_mtime for entry in os.scandir(os.path.join(DASHCAM_ROOT, name))), 0.0)
    except OSError:
      continue
  return not 0 <= time.time() - newest < SETTLE_S  # noqa: TID251 -- file times are wall-clock time


def minutes(record: dict) -> list[str]:
  """Those with a finished log. One cut off by a power loss stays locked for good and is left out."""
  return [segment for segment in bookmarks.around(record["segment"]) if segment_is_complete(segment)]


def unsent(record: dict, records: list[dict]) -> list[str]:
  """Without what went before, also with another bookmark a little earlier; the bookmarked minute itself always goes."""
  gone = {segment for other in records if other["id"] != record["id"] for segment in other["sent"]} - {record["segment"]}
  return [segment for segment in minutes(record) if segment not in gone and segment not in record["sent"]]


def reason(record: dict, segments: list[str], records: list[dict]) -> dict[str, str]:
  """The note that goes with the log. It has one moment, also when its minute went before; other bookmarks whose minute goes
  along are named in words."""
  also = [f"{segment_index(other['segment'])}번 {other['offset']:.0f}초" for other in records
          if other["id"] != record["id"] and other["state"] in OPEN and other["segment"] in segments]
  text = "화면에서 북마크한 순간" + (f" (같이 북마크한 순간: {', '.join(also)})" if also else "")
  if record["segment"] in segments and all(item["kind"] == "rlog" for item in segment_file_summary(segment_dir(record["segment"]))):
    text += " (북마크한 구간에 영상 없음)"
  return upload.upload_reason_meta({"text": text, "at": {key: record[key] for key in ("segment", "offset", "epoch")}}, [record["segment"]])


def settle(records: list[dict], there: set[str]) -> None:
  """All of it has gone, whichever way it went. Without the bookmarked minute itself that is not so; one that a power loss cut
  off never will."""
  for record in records if there else ():
    if record["state"] not in OPEN or not ready(record) or unsent(record, records):
      continue
    if record["segment"] in record["sent"]:
      change(record["id"], state=bookmarks.SENT)
    elif locked(record["segment"]):
      change(record["id"], state=bookmarks.DISMISSED)


def clear(records: list[dict], there: set[str]) -> None:
  """Forget those whose log is gone, and those that are done with. A done one stays while what it sent may spare another one."""
  if not there:
    return
  wanted = {route_name(record["segment"]) for record in records if record["state"] in OPEN and record["segment"] in there}
  for record in records:
    route = route_name(record["segment"])
    if record["segment"] in there and (record["state"] in OPEN or route in wanted or recording(route)):
      continue
    with _lock:
      if bookmarks.remove(record["id"]):
        _unwritten.pop(record["id"], None)


class Uploader:
  def __init__(self):
    self.next_try: dict[str, float] = {}     # bookmark -> monotonic time
    self.known: tuple[str, Any, float] = ("none", None, -NETWORK_S)     # the kind of network, its route, when that was asked

  def connection(self) -> tuple[str, Any]:
    """"wifi", "mobile" or "none", and the route it is true of. A hotspot that says that it costs money counts as mobile."""
    route, now = road_map.route(), time.monotonic()
    if route is None:
      return "none", None
    kind, known, asked = self.known
    if route != known or now - asked >= NETWORK_S:
      device, network = road_map.connection()
      if device != route[0] or road_map.route() != route:      # it changes right now: the kind may be that of another one
        return "none", None
      kind = {"wifi": "wifi", "guessed": "wifi", "none": "none"}.get(network, "mobile")
      self.known = kind, route, now
    return kind, route

  def look(self) -> tuple[dict, list[str], dict, tuple[str, Any]] | None:
    """The bookmark to send now, its minutes, their note, and the connection. Off the event loop."""
    records = every()
    if not records:
      return None
    there = logs()
    settle(records, there)
    clear(records, there)
    wanted = mode()
    if wanted == OFF:
      return None
    for record in records:
      if record["state"] != bookmarks.WAITING or time.monotonic() < self.next_try.get(record["id"], 0.0) or \
         not present([record["segment"]]) or not ready(record):
        continue
      segments = unsent(record, records)
      if not segments:      # sent, or no minute of it can be read
        continue
      connection = self.connection()
      if connection[0] == "none" or wanted == WIFI and connection[0] != "wifi":
        return None
      return record, segments, reason(record, segments, records), connection
    return None

  def may_go_on(self) -> bool:
    """While it is being sent: the setting, and the network behind the same route, may have changed."""
    wanted = mode()
    return wanted == ALWAYS or wanted == WIFI and self.connection()[0] == "wifi"

  async def run(self) -> None:
    while True:
      try:
        await asyncio.to_thread(write_again)
        found = await asyncio.to_thread(self.look) if upload_jobs.running_job() is None else None
        if found is not None and upload_jobs.running_job() is None:
          await self.send(*found)
      except Exception:
        LOG.exception("bookmark upload")
      await asyncio.sleep(WAIT_S if mode() != OFF else OFF_WAIT_S)

  async def send(self, record: dict, segments: list[str], note: dict[str, str], connection: tuple[str, Any]) -> None:
    kind, route = connection

    def stay() -> bool:
      # From Wi-Fi not on to mobile data when the car drives off, nor when the driver takes the setting back: looked at before
      # the first request, every file, every new try and every megabyte.
      wanted = mode()
      return wanted == ALWAYS or wanted == WIFI and kind == "wifi" and road_map.route() == route
    started = start(record["id"], segments, note, (bookmarks.WAITING,), stay, concurrency=1)     # one minute at a time: the car may be driving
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


def start(bookmark: str, segments: list[str], note: dict[str, str], states: tuple[str, ...] = OPEN, stay: Callable[[], bool] | None = None,
          **options: Any) -> tuple[dict, asyncio.Task] | None:
  """In one go on the event loop: "Don't send" and another setting either came before, or find the job and stop it."""
  record = find(bookmark)
  segments = [segment for segment in segments if record is not None and segment not in record["sent"]]
  if not segments or record["state"] not in states or stay is not None and not stay():
    return None
  job = upload_jobs.create_job(segments, reason_meta=note, stay=stay, **options)
  job["bookmark"] = bookmark
  return job, upload_jobs.start_job(job)


def arrived(segment: str) -> None:
  """Another way to send the same minutes counts too: "Send this scene", or the whole drive."""
  with _lock:
    for record in every(near=segment):
      if record["state"] in OPEN and segment not in record["sent"]:
        save({**record, "sent": [*record["sent"], segment]})


def ended(job: dict) -> None:
  settle(every(), logs())
  if job.get("bookmark") and job["status"] == "canceled" and not job.get("paused"):
    change(job["bookmark"], state=bookmarks.HELD)      # stopped by hand: not again by itself


def offers(uploader: Uploader) -> dict:
  """For the logs page: what is bookmarked and not sent, with the reason. Not what is going out now or in a moment."""
  records, wanted, running = every(), mode(), upload_jobs.running_job()
  connection = uploader.connection()[0] if any(record["state"] == bookmarks.WAITING for record in records) and wanted != OFF else ""
  out = []
  for record in reversed(records):
    if record["state"] not in OPEN or not present([record["segment"]]) or not ready(record):
      continue
    segments = unsent(record, records)
    if not segments or running is not None and (running.get("bookmark") == record["id"] or set(segments) <= set(running["segments"])):
      continue
    if record["state"] == bookmarks.HELD:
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
                "segments": segments, "minutes": len(segments), "bytes": size, "why": why})
  return {"ok": True, "bookmarks": out}


UPLOADER = Uploader()


async def api_bookmarks(request: web.Request) -> web.Response:
  return web.json_response(await asyncio.to_thread(offers, UPLOADER))


async def _record(request: web.Request) -> dict | None:
  try:
    body = await request.json()
  except ValueError:
    body = None
  bookmark = body.get("id") if isinstance(body, dict) else None
  return await asyncio.to_thread(find, bookmark) if isinstance(bookmark, str) else None


async def api_bookmark_send(request: web.Request) -> web.Response:
  """What the driver asks for goes over the connection there is, whatever the setting says."""
  record = await _record(request)
  if record is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  if not await asyncio.to_thread(ready, record):
    return web.json_response({"ok": False, "error": "still recording"}, status=409)
  records = await asyncio.to_thread(every)
  segments = await asyncio.to_thread(unsent, record, records)
  if not segments:
    return web.json_response({"ok": False, "error": "no finished log"}, status=409)
  running = upload_jobs.running_job()
  if running:
    return web.json_response({"ok": False, "error": "upload already running", "job_id": running["id"],
                              "job": upload_jobs.snapshot(running)}, status=409)
  started = start(record["id"], segments, await asyncio.to_thread(reason, record, segments, records))
  if started is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  return web.json_response({"ok": True, "job_id": started[0]["id"], "status": started[0]["status"], "segments": started[0]["segments"]})


async def api_bookmark_dismiss(request: web.Request) -> web.Response:
  record = await _record(request)
  written = record and await asyncio.to_thread(change, record["id"], state=bookmarks.DISMISSED)
  if written is None:
    return web.json_response({"ok": False, "error": "bookmark not found"}, status=404)
  running = upload_jobs.running_job()
  if running and running.get("bookmark") == record["id"]:
    upload_jobs.cancel_job(running["id"])
  if not written:     # it holds until the next start only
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
