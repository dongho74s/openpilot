"""Share a stretch of a drive as a link anyone can open (Carrot Web > dashcam player > 구간 공유).

The comma reads the rlog of the chosen range into frame-aligned driving data (share_bundle), then sends that
data and the untouched qcamera.ts files to the WIP-FR clip server on hyuklee-server. The server cuts exactly
those frames into an MP4 and serves a viewer page at https://clip.hyuklee.cc/<id>. The comma keeps a list of its
own shares with the key that deletes each one.

Nothing runs while the car is on: a share is refused onroad and stops if the car turns on mid-way.
No GPS leaves the car (share_bundle carries none), and the device is named to the server only by a hash.
"""
from __future__ import annotations

import asyncio
import gzip
import hashlib
import json
import os
import re
import threading
import time
import uuid
from collections.abc import Callable, Iterable
from typing import Any

from aiohttp import ClientSession, ClientTimeout, web

from ...config import CARROT_STATE_DIR, DASHCAM_ROOT
from ...services.params import HAS_PARAMS, Params
from . import share_bundle as sb
from .paths import route_name, safe_segment, segment_index

SHARE_SERVER_URL = "https://hyuklee-server.tail815b6e.ts.net/clip"
SHARES_PATH = os.path.join(CARROT_STATE_DIR, "clip_shares.json")
SHARES_KEEP = 100
RLOG_NAMES = ("rlog.zst", "rlog", "rlog.bz2")
SOURCE_NAME = "qcamera.ts"
TITLE_MAX = 80
NOTE_MAX = 200
JOB_STALE_SECONDS = 15 * 60
PROCESS_TIMEOUT_S = 6 * 60
POLL_INTERVAL_S = 2.0
ID_RE = re.compile(r"^[A-Za-z0-9]{10}$")

PHASE_BUILDING = "building"
PHASE_UPLOADING = "uploading"
PHASE_PROCESSING = "processing"
PHASE_READY = "ready"
PHASE_FAILED = "failed"

_job: dict[str, Any] | None = None
_shares_lock = threading.Lock()


class ShareError(Exception):
  """A failure with a message the driver can read (Korean).

  ``keep`` leaves the clip on the server and in the list (the server may still finish it).
  """

  def __init__(self, message: str, keep: bool = False):
    super().__init__(message)
    self.keep = keep


# --------------------------------------------------------------------------------------------- helpers
def share_server_url() -> str:
  return (os.environ.get("CARROT_CLIP_SHARE_URL", "").strip() or SHARE_SERVER_URL).rstrip("/")


def _params() -> Any | None:
  if not HAS_PARAMS:
    return None
  try:
    return Params()
  except Exception:
    return None


def is_onroad(params: Any | None = None) -> bool:
  params = params if params is not None else _params()
  if params is None:
    return False
  try:
    return bool(params.get_bool("IsOnroad"))
  except Exception:
    return False


def device_hash(params: Any | None = None) -> str:
  """The server only needs a stable name for rate limits, never the dongle id itself."""
  params = params if params is not None else _params()
  dongle = ""
  if params is not None:
    try:
      raw = params.get("DongleId")
      dongle = raw.decode() if isinstance(raw, bytes) else str(raw or "")
    except Exception:
      dongle = ""
  return hashlib.sha256(f"carrot-clip-share:{dongle or 'unknown'}".encode()).hexdigest()[:20]


def one_line(value: Any, limit: int) -> str:
  text = " ".join(str(value or "").split())
  return text[:limit]


def route_segments(segment: str, root: str = DASHCAM_ROOT) -> list[str]:
  """The route's segment folders on the device, in segment order."""
  route = route_name(segment)
  prefix = f"{route}--"
  try:
    names = [n for n in os.listdir(root) if n.startswith(prefix) and n[len(prefix):].isdigit()]
  except OSError:
    names = []
  return sorted(names, key=segment_index)


def rlog_path(segment_path: str) -> str:
  for name in RLOG_NAMES:
    path = os.path.join(segment_path, name)
    if os.path.isfile(path) and os.path.getsize(path) > 0:
      return path
  raise ShareError("이 구간의 주행 기록(rlog)이 기기에 없어요.")


def source_path(segment_path: str) -> str:
  path = os.path.join(segment_path, SOURCE_NAME)
  if not os.path.isfile(path) or os.path.getsize(path) <= 0:
    raise ShareError("이 구간의 영상(qcamera)이 기기에 없어요.")
  return path


def default_reader(path: str) -> list[Any]:
  from openpilot.tools.lib.logreader import LogReader
  return list(LogReader(path, sort_by_time=True, only_union_types=True))


def build_bundle(segment: str, start_s: float, end_s: float, *, root: str = DASHCAM_ROOT,
                 reader: Callable[[str], Iterable[Any]] = default_reader,
                 should_stop: Callable[[], bool] = lambda: False) -> tuple[dict[str, Any], list[sb.SegmentSpan], list[str]]:
  """Driving data for the range plus the qcamera files that hold it."""
  try:
    spans = sb.plan_spans(route_segments(segment, root), segment, start_s, end_s)
  except sb.ShareBundleError as exc:
    raise ShareError(_plan_message(str(exc))) from exc
  sources = [source_path(os.path.join(root, span.name)) for span in spans]
  builder = sb.ClipBuilder()
  for span in spans:
    if should_stop():
      raise ShareError("주행이 시작돼서 공유를 멈췄어요.")
    events = list(reader(rlog_path(os.path.join(root, span.name))))
    got = builder.add_segment(lambda events=events: events, span)
    if got != span.frames:
      raise ShareError("주행 기록에 이 구간의 일부 프레임이 없어요. 범위를 조금 옮겨 보세요.")
  try:
    bundle = builder.bundle(spans, route_name(segment))
  except sb.ShareBundleError as exc:
    raise ShareError("이 구간의 주행 기록을 읽지 못했어요.") from exc
  return bundle, spans, sources


def _plan_message(code: str) -> str:
  return {
    "segment not found": "구간을 찾지 못했어요.",
    "bad range": "범위가 올바르지 않아요.",
    "clip too short": "1초보다 길게 골라 주세요.",
    "clip too long": "최대 60초까지 공유할 수 있어요.",
    "start is past the segment": "시작 위치가 구간 밖이에요.",
    "the range runs into a segment that is not on the device": "다음 구간이 기기에 없어서 그만큼 공유할 수 없어요.",
  }.get(code, "범위를 확인해 주세요.")


def encode_bundle(bundle: dict[str, Any]) -> bytes:
  raw = json.dumps(bundle, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode()
  return gzip.compress(raw, compresslevel=6)


# --------------------------------------------------------------------------------------------- shares list
def load_shares(path: str = SHARES_PATH) -> list[dict[str, Any]]:
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
  except (OSError, ValueError):
    return []
  return [s for s in data if isinstance(s, dict) and ID_RE.match(str(s.get("id") or ""))] if isinstance(data, list) else []


def save_shares(shares: list[dict[str, Any]], path: str = SHARES_PATH) -> None:
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  with os.fdopen(fd, "w", encoding="utf-8") as f:
    json.dump(shares[-SHARES_KEEP:], f, ensure_ascii=False)
  os.replace(tmp, path)


def add_share(entry: dict[str, Any], path: str = SHARES_PATH) -> None:
  with _shares_lock:
    shares = [s for s in load_shares(path) if s.get("id") != entry.get("id")]
    shares.append(entry)
    save_shares(shares, path)


def remove_share(share_id: str, path: str = SHARES_PATH) -> None:
  with _shares_lock:
    save_shares([s for s in load_shares(path) if s.get("id") != share_id], path)


def public_share(entry: dict[str, Any]) -> dict[str, Any]:
  """What the page sees: everything but the delete key."""
  return {k: entry.get(k) for k in ("id", "url", "title", "note", "segment", "start", "end", "durationS", "created")}


def safe_link(value: Any) -> str:
  url = str(value or "")
  return url if re.match(r"^https://[A-Za-z0-9.-]+(?::\d+)?/[A-Za-z0-9/_-]*$", url) else ""


# --------------------------------------------------------------------------------------------- job
def job_snapshot(job: dict[str, Any] | None) -> dict[str, Any] | None:
  if not job:
    return None
  return {k: job.get(k) for k in ("id", "phase", "message", "percent", "url", "error", "segment", "start", "end",
                                  "title", "started", "updated")}


def current_job() -> dict[str, Any] | None:
  global _job
  if _job and _job.get("phase") not in (PHASE_READY, PHASE_FAILED) and time.time() - _job.get("updated", 0) > JOB_STALE_SECONDS:
    _job.update(phase=PHASE_FAILED, error="공유 작업이 너무 오래 걸려 멈췄어요.", updated=time.time())
  return _job


def _set(job: dict[str, Any], **fields: Any) -> None:
  job.update(fields)
  job["updated"] = time.time()


def _settle(future: asyncio.Future, result: Any, exc: BaseException | None) -> None:
  if future.done():
    return
  if exc is not None:
    future.set_exception(exc)
  else:
    future.set_result(result)


async def _run_in_thread(fn: Callable[[], Any]) -> Any:
  """Run CPU-heavy log parsing on its own low-priority thread so Carrot Web stays responsive."""
  loop = asyncio.get_running_loop()
  future: asyncio.Future = loop.create_future()

  def target() -> None:
    try:
      os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 15)
    except (AttributeError, OSError):
      pass
    try:
      result = fn()
    except BaseException as exc:  # noqa: BLE001 - handed to the awaiting coroutine
      # Bind the exception now: Python unbinds ``exc`` when this block ends, before the loop runs the callback.
      loop.call_soon_threadsafe(_settle, future, None, exc)
    else:
      loop.call_soon_threadsafe(_settle, future, result, None)

  threading.Thread(target=target, name="clip-share-build", daemon=True).start()
  return await future


async def _json(resp: Any) -> dict[str, Any]:
  try:
    body = await resp.json(content_type=None)
  except Exception:
    body = {}
  return body if isinstance(body, dict) else {}


async def run_share(job: dict[str, Any], *, root: str = DASHCAM_ROOT, server: str | None = None,
                    reader: Callable[[str], Iterable[Any]] = default_reader,
                    onroad: Callable[[], bool] = is_onroad, shares_path: str = SHARES_PATH,
                    poll_interval: float = POLL_INTERVAL_S) -> None:
  server = (server or share_server_url()).rstrip("/")
  made: dict[str, str] = {}
  try:
    _set(job, phase=PHASE_BUILDING, message="주행 기록을 읽는 중", percent=3)
    bundle, spans, sources = await _run_in_thread(
      lambda: build_bundle(job["segment"], job["start"], job["end"], root=root, reader=reader, should_stop=onroad))
    data = encode_bundle(bundle)
    if onroad():
      raise ShareError("주행이 시작돼서 공유를 멈췄어요.")

    timeout = ClientTimeout(total=None, connect=20, sock_read=120)
    async with ClientSession(timeout=timeout) as session:
      _set(job, phase=PHASE_UPLOADING, message="서버에 올리는 중", percent=25)
      meta = bundle.get("meta") or {}
      body = {
        "device": job.get("device") or device_hash(),
        "sources": [{"first": s.first, "last": s.last} for s in spans],
        "startWallMs": meta.get("startWallMs"),
        "title": job.get("title") or "",
        "note": job.get("note") or "",
        "car": meta.get("car") or "",
        "route": route_name(job["segment"]),
      }
      async with session.post(f"{server}/api/v1/clips", json=body) as resp:
        created = await _json(resp)
        if resp.status != 200 or not created.get("ok"):
          raise ShareError(_server_message(resp.status, created))
      clip_id, token = str(created.get("id") or ""), str(created.get("token") or "")
      url, delete_key = safe_link(created.get("url")), str(created.get("deleteKey") or "")
      if not ID_RE.match(clip_id) or not token or not url or not delete_key:
        raise ShareError("공유 서버의 답을 이해하지 못했어요.")
      # Keep the delete key as soon as the server made the clip, so a failure later can still be cleaned up.
      entry = {"id": clip_id, "url": url, "deleteKey": delete_key, "title": job.get("title") or "",
               "note": job.get("note") or "", "segment": job["segment"], "start": job["start"], "end": job["end"],
               "durationS": round(bundle["frames"] / sb.FPS, 1), "created": int(time.time())}
      add_share(entry, shares_path)
      made.update(id=clip_id, deleteKey=delete_key)
      headers = {"Authorization": f"Bearer {token}"}

      total = len(data) + sum(os.path.getsize(p) for p in sources)
      sent = 0
      async with session.put(f"{server}/api/v1/clips/{clip_id}/data", data=data,
                             headers={**headers, "Content-Type": "application/gzip"}) as resp:
        if resp.status != 200:
          raise ShareError(_server_message(resp.status, await _json(resp)))
      sent += len(data)
      for index, path in enumerate(sources):
        if onroad():
          raise ShareError("주행이 시작돼서 공유를 멈췄어요.")
        _set(job, percent=25 + int(55 * sent / max(1, total)))
        with open(path, "rb") as f:
          payload = f.read()
        async with session.put(f"{server}/api/v1/clips/{clip_id}/source/{index}", data=payload,
                               headers={**headers, "Content-Type": "video/mp2t"}) as resp:
          if resp.status != 200:
            raise ShareError(_server_message(resp.status, await _json(resp)))
        sent += len(payload)

      _set(job, phase=PHASE_PROCESSING, message="서버에서 영상을 자르는 중", percent=82)
      async with session.post(f"{server}/api/v1/clips/{clip_id}/finish", headers=headers) as resp:
        if resp.status != 200:
          raise ShareError(_server_message(resp.status, await _json(resp)))
      deadline = time.monotonic() + PROCESS_TIMEOUT_S
      while True:
        await asyncio.sleep(poll_interval)
        async with session.get(f"{server}/api/v1/clips/{clip_id}/status", headers=headers) as resp:
          status = await _json(resp)
        state = status.get("state")
        if state == "ready":
          break
        if state == "failed":
          raise ShareError("서버에서 영상을 만들지 못했어요.")
        if time.monotonic() > deadline:
          raise ShareError("서버가 영상을 너무 오래 만들고 있어요. 잠시 뒤 목록에서 확인해 주세요.", keep=True)
        _set(job, percent=min(97, int(job.get("percent") or 82) + 2))
    _set(job, phase=PHASE_READY, message="링크가 준비됐어요", percent=100, url=url)
  except ShareError as exc:
    _set(job, phase=PHASE_FAILED, error=str(exc), message=str(exc))
    if not exc.keep:
      await _discard(server, made, shares_path)
  except asyncio.CancelledError:
    _set(job, phase=PHASE_FAILED, error="공유를 취소했어요.", message="공유를 취소했어요.")
    await _discard(server, made, shares_path)
    raise
  except Exception as exc:  # noqa: BLE001 - shown to the driver, details in the log
    print(f"[clip-share] {type(exc).__name__}: {exc}", flush=True)
    _set(job, phase=PHASE_FAILED, error="공유 서버에 연결하지 못했어요. 인터넷 연결을 확인해 주세요.",
         message="공유 서버에 연결하지 못했어요.")
    await _discard(server, made, shares_path)


async def _discard(server: str, made: dict[str, str], shares_path: str) -> None:
  """A share that failed after the server made it: ask the server to drop it and forget it here.

  If the server cannot be reached the unfinished clip still expires there on its own (30 minutes).
  """
  if not made.get("id"):
    return
  remove_share(made["id"], shares_path)
  try:
    async with ClientSession(timeout=ClientTimeout(total=10)) as session:
      async with session.post(f"{server}/api/v1/clips/{made['id']}/delete", headers={"X-Delete-Key": made["deleteKey"]}):
        pass
  except Exception:
    pass


def _server_message(status: int, body: dict[str, Any]) -> str:
  if status == 429:
    return "지금은 공유가 너무 많아요. 잠시 뒤 다시 해 주세요."
  if status == 507:
    return "공유 서버의 저장 공간이 부족해요."
  if status == 413:
    return "영상이나 기록이 너무 커요."
  return f"공유 서버가 요청을 받지 않았어요 ({status})."


# --------------------------------------------------------------------------------------------- routes
async def _body(request: web.Request) -> dict[str, Any]:
  try:
    body = await request.json()
  except Exception as exc:
    raise web.HTTPBadRequest(text="bad json") from exc
  if not isinstance(body, dict):
    raise web.HTTPBadRequest(text="bad json")
  return body


def _number(value: Any) -> float:
  try:
    out = float(value)
  except (TypeError, ValueError) as exc:
    raise web.HTTPBadRequest(text="bad range") from exc
  if out != out or out in (float("inf"), float("-inf")):
    raise web.HTTPBadRequest(text="bad range")
  return out


async def api_share_start(request: web.Request) -> web.Response:
  global _job
  body = await _body(request)
  segment = safe_segment(str(body.get("segment") or ""))
  start, end = _number(body.get("start")), _number(body.get("end"))
  job = current_job()
  if job and job.get("phase") not in (PHASE_READY, PHASE_FAILED):
    return web.json_response({"ok": False, "error": "이미 공유를 만드는 중이에요.", "job": job_snapshot(job)}, status=409)
  if is_onroad():
    return web.json_response({"ok": False, "error": "차가 켜져 있을 때는 공유할 수 없어요. 시동을 끈 뒤 해 주세요."}, status=409)
  _job = {
    "id": uuid.uuid4().hex[:12], "phase": PHASE_BUILDING, "message": "준비 중", "percent": 0, "url": "", "error": "",
    "segment": segment, "start": start, "end": end, "title": one_line(body.get("title"), TITLE_MAX),
    "note": one_line(body.get("note"), NOTE_MAX), "device": device_hash(), "started": time.time(), "updated": time.time(),
  }
  task = asyncio.get_running_loop().create_task(run_share(_job))
  _job["_task"] = task
  return web.json_response({"ok": True, "job": job_snapshot(_job)})


async def api_share_job(request: web.Request) -> web.Response:
  return web.json_response({"ok": True, "job": job_snapshot(current_job())})


async def api_share_list(request: web.Request) -> web.Response:
  shares = [public_share(s) for s in reversed(load_shares())]
  return web.json_response({"ok": True, "shares": shares})


async def api_share_delete(request: web.Request) -> web.Response:
  body = await _body(request)
  share_id = str(body.get("id") or "")
  if not ID_RE.match(share_id):
    raise web.HTTPBadRequest(text="bad id")
  entry = next((s for s in load_shares() if s.get("id") == share_id), None)
  if entry is None:
    return web.json_response({"ok": False, "error": "목록에 없는 공유예요."}, status=404)
  try:
    async with ClientSession(timeout=ClientTimeout(total=15)) as session:
      async with session.post(f"{share_server_url()}/api/v1/clips/{share_id}/delete",
                              headers={"X-Delete-Key": str(entry.get("deleteKey") or "")}) as resp:
        status = resp.status
  except Exception:
    return web.json_response({"ok": False, "error": "공유 서버에 연결하지 못했어요. 인터넷 연결을 확인해 주세요."}, status=502)
  if status not in (200, 404):
    return web.json_response({"ok": False, "error": f"공유 서버가 지우지 않았어요 ({status})."}, status=502)
  remove_share(share_id)
  return web.json_response({"ok": True})


def register(app: web.Application) -> None:
  app.router.add_post("/api/dashcam/share/start", api_share_start)
  app.router.add_get("/api/dashcam/share/job", api_share_job)
  app.router.add_get("/api/dashcam/share/list", api_share_list)
  app.router.add_post("/api/dashcam/share/delete", api_share_delete)
