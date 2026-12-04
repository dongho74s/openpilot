import base64
import math
import os
import re
import subprocess
from typing import Any

from aiohttp import ClientSession, ClientTimeout

from openpilot.system.hardware import HARDWARE
from openpilot.selfdrive.carrot.web_upload import CARROT_WEB_UPLOAD_URL, normalize_base_url, web_upload_settings

from ...config import DASHCAM_DEFAULT_DISCORD_KEY, DASHCAM_DEFAULT_DISCORD_WEBHOOK
from ...services.dashcam_upload_report import (
  discord_content,
  upload_message_lines as upload_message_lines,
  upload_share_text as upload_share_text,
)
from ...services.params import HAS_PARAMS, Params
from ...services.web_settings import read_web_settings


def param_text(params: Any, key: str, default: str = "unknown") -> str:
  try:
    if not params:
      return default
    value = params.get(key)
    if isinstance(value, bytes):
      value = value.decode("utf-8", errors="replace")
    value = str(value or "").strip()
    return value or default
  except Exception:
    return default


def repo_dir() -> str:
  return os.environ.get("CARROT_REPO_DIR", "/data/openpilot")


def git_text(args: list[str], default: str = "") -> str:
  try:
    result = subprocess.run(
      ["git", *args],
      cwd=repo_dir(),
      capture_output=True,
      text=True,
      timeout=4,
    )
    if result.returncode == 0:
      value = (result.stdout or "").strip()
      return value or default
  except Exception:
    pass
  return default


def device_serial(params: Any) -> str:
  for key in ("HardwareSerial", "DeviceSerial", "Serial", "CarrotSerial"):
    value = param_text(params, key, "")
    if value:
      return value
  for env_key in ("CARROT_DEVICE_SERIAL", "DEVICE_SERIAL", "SERIAL"):
    value = os.environ.get(env_key, "").strip()
    if value:
      return value
  try:
    getter = getattr(HARDWARE, "get_serial", None)
    if callable(getter):
      value = str(getter() or "").strip()
      if value:
        return value
  except Exception:
    pass
  return "unknown"


def upload_metadata(params: Any) -> dict[str, str]:
  return {
    "carName": param_text(params, "CarName", "none"),
    "dongleId": param_text(params, "DongleId", "unknown"),
    "serial": device_serial(params),
    "branch": git_text(["branch", "--show-current"], "unknown"),
    "commit": git_text(["rev-parse", "--short", "HEAD"], "unknown"),
    "commitDate": git_text(["show", "-s", "--date=format:%Y-%m-%d %H:%M:%S", "--format=%cd", "HEAD"], "unknown"),
  }


def current_upload_metadata() -> dict[str, str]:
  return upload_metadata(Params() if HAS_PARAMS else None)


def decode_obfuscated(value: str, key: str) -> str:
  try:
    token = str(value or "").strip()
    key_bytes = str(key or "").encode("utf-8")
    if not token or not key_bytes:
      return ""
    raw = base64.urlsafe_b64decode(token + "=" * (-len(token) % 4))
    decoded = bytes(raw[i] ^ key_bytes[i % len(key_bytes)] for i in range(len(raw)))
    return decoded.decode("utf-8", errors="ignore").strip()
  except Exception:
    return ""


def uses_carrot_upload_server(base_url: str | None) -> bool:
  """True only when the logs went to the Carrot upload server."""
  if base_url is None:
    return False
  try:
    return normalize_base_url(base_url).casefold() == normalize_base_url(CARROT_WEB_UPLOAD_URL).casefold()
  except ValueError:
    return False


def discord_webhook_url(params: Any, base_url: str | None = None) -> str:
  for key in ("CARROT_DISCORD_WEBHOOK_URL", "DISCORD_WEBHOOK_URL"):
    value = os.environ.get(key, "").strip()
    if value:
      return value
  for key in ("CarrotDiscordWebhookUrl", "CarrotDiscordWebhookURL", "DiscordWebhookUrl", "DiscordWebhookURL"):
    value = param_text(params, key, "")
    if value:
      return value
  if os.environ.get("CARROT_DISCORD_WEBHOOK_DISABLE", "").strip().lower() in {"1", "true", "yes", "on"}:
    return ""
  # The built-in webhook reports to the Carrot Discord with links into the Carrot upload server.
  # When the logs went anywhere else (WIP-FR's default receiver included) those links are useless
  # there and the report would only hand the device's identity to a third party; that receiver
  # notifies its owner itself.
  if not uses_carrot_upload_server(base_url):
    return ""
  return decode_obfuscated(DASHCAM_DEFAULT_DISCORD_WEBHOOK, DASHCAM_DEFAULT_DISCORD_KEY)


async def send_discord_webhook(url: str, payload: dict[str, Any]) -> dict[str, Any]:
  url = (url or "").strip()
  if not url:
    return {"configured": False, "ok": False, "skipped": True}
  if not url.startswith(("http://", "https://")):
    return {"configured": True, "ok": False, "error": "invalid webhook url"}
  body = {
    "username": "Carrot Dashcam",
    "content": discord_content(payload),
    "allowed_mentions": {"parse": []},
    "flags": 4,
  }
  try:
    timeout = ClientTimeout(total=12)
    async with ClientSession(timeout=timeout) as session:
      async with session.post(url, json=body) as resp:
        text = await resp.text()
        if 200 <= resp.status < 300:
          return {"configured": True, "ok": True, "status": resp.status}
        return {"configured": True, "ok": False, "status": resp.status, "error": text[:500]}
  except Exception as e:
    return {"configured": True, "ok": False, "error": str(e)}


UPLOAD_REASON_TAGS = ("steer", "brake", "accel", "disengage", "navdy", "screen", "other")
UPLOAD_REASON_TEXT_MAX = 300
_REASON_UNPRINTABLE = re.compile("[\x00-\x1f\x7f-\x9f\u2028\u2029\u200b-\u200f\u202a-\u202e\u2066-\u2069\ufeff]")


def _finite(value: Any) -> float | None:
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return None
  number = float(value)
  return number if math.isfinite(number) else None


def upload_reason_meta(reason: Any, segments: list[str]) -> dict[str, str]:
  """The uploader's note from the Upload Logs dialog as session metadata for the WIP-FR receiver.

  reason: {"tags": [ids], "text": one line, "at": {"segment": one of segments, "offset": s, "epoch": unix s}}.
  Unknown tags and parts that do not check out are dropped; a wrong shape is the caller's error (ValueError)."""
  if reason is None:
    return {}
  if not isinstance(reason, dict):
    raise ValueError("reason must be an object")
  meta: dict[str, str] = {}
  tags = reason.get("tags", [])
  if not isinstance(tags, list):
    raise ValueError("reason.tags must be a list")
  picked = [tag for tag in dict.fromkeys(str(tag) for tag in tags[:20]) if tag in UPLOAD_REASON_TAGS]
  if picked:
    meta["reasonTags"] = ",".join(picked)
  text = reason.get("text", "")
  if not isinstance(text, str):
    raise ValueError("reason.text must be a string")
  text = " ".join(_REASON_UNPRINTABLE.sub(" ", text[:4000]).split())[:UPLOAD_REASON_TEXT_MAX]
  if text:
    meta["reason"] = text
  at = reason.get("at")
  if at is not None:
    if not isinstance(at, dict):
      raise ValueError("reason.at must be an object")
    segment = str(at.get("segment") or "")
    offset = _finite(at.get("offset"))
    if segment in segments and offset is not None and 0 <= offset <= 3600:
      meta["reasonSegment"] = segment
      meta["reasonOffset"] = str(int(offset))
      epoch = _finite(at.get("epoch"))
      if epoch is not None and 1_500_000_000 <= epoch <= 4_102_444_800:
        meta["reasonEpoch"] = str(int(epoch))
  return meta


def upload_target_settings() -> tuple[str, str]:
  try:
    settings = read_web_settings()
  except Exception:
    settings = {}
  return web_upload_settings(settings)
