"""Moments the driver bookmarked with three taps on the screen, one small JSON file each.

feedbackd writes one when it happens. The web server (server/features/dashcam/bookmark_upload.py) sends the minutes around it, or
asks on the logs page, and says so in the file. Until then the deleter keeps those minutes to the last. Only the standard library:
the deleter imports this."""
import itertools
import json
import logging
import math
import os
import re
import secrets
import time

BOOKMARK_DIR = os.path.join(os.environ.get("CARROT_DATA_DIR", "/data/carrot"), "state", "bookmarks")
BEFORE, AFTER = 5, 1            # the minutes that are sent, as with "Send this scene" of the logs page
WAITING, HELD, SENT, DISMISSED = "waiting", "held", "sent", "dismissed"     # held: sent only when asked to
KEPT = 5                        # the newest bookmarks still to send hold their minutes back from the deleter
READ_MAX = 200                  # read in one go: with more of them they take turns
MINUTE_S = 60.
ID = re.compile(r"[0-9A-Za-z_-]{1,80}\Z")
SEGMENT = re.compile(r"([0-9A-Za-z_-]+)--(\d+)\Z")
NAME = re.compile(r"((?P<route>[0-9A-Za-z_-]+)--(?P<index>\d+)-(?P<tenths>\d+)-[0-9a-f]+)\.json\Z")    # what add() calls a file


def split(segment: str) -> tuple[str, int]:
  match = SEGMENT.match(segment)
  if match is None:
    raise ValueError(f"not a segment: {segment!r}")
  return match[1], int(match[2])


def around(segment: str) -> list[str]:
  route, index = split(segment)
  return [f"{route}--{i}" for i in range(max(0, index - BEFORE), index + AFTER + 1)]


def newest_segment(log_root: str, route: str) -> str | None:
  """The one being written, when the route is the current one."""
  indexes = [int(name[len(route) + 2:]) for name in os.listdir(log_root)
             if name.startswith(route + "--") and name[len(route) + 2:].isdigit()]
  return f"{route}--{max(indexes)}" if indexes else None


def began(folder: str) -> float:
  for name in ("rlog.lock", ""):       # loggerd makes the lock when the minute begins
    try:
      return os.stat(os.path.join(folder, name)).st_mtime
    except OSError:
      continue
  return 0.


def place(log_root: str, route: str, when: float) -> tuple[str, float] | None:
  """The minute that was being written at that time, and the seconds into it."""
  segment = newest_segment(log_root, route) if route else None
  if segment is None:
    return None
  offset = when - began(os.path.join(log_root, segment))
  index = split(segment)[1]
  if -5. < offset < 0. and index > 0 and os.path.isdir(os.path.join(log_root, before := f"{route}--{index - 1}")):
    return before, round(MINUTE_S + offset, 1)     # the next one began between the tap and now
  return segment, round(offset, 1) if 0. <= offset <= 90. else 0.     # else the clock was set since


def write(record: dict, directory: str | None = None, new: bool = False) -> None:
  """OSError: not saved for good. A new one counts as soon as it is there for everyone: before that there was nothing. A change
  whose folder was not synced may be gone after a power cut, and what was before it back."""
  directory = directory or BOOKMARK_DIR
  os.makedirs(directory, exist_ok=True)
  path = os.path.join(directory, f"{record['id']}.json")
  tmp = f"{path}.tmp{os.getpid()}"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(record, f, ensure_ascii=False, separators=(",", ":"))
    f.flush()
    os.fsync(f.fileno())        # the car may be switched off right after
  os.replace(tmp, path)
  try:
    folder = os.open(directory, os.O_RDONLY)
    try:
      os.fsync(folder)          # the name is in the folder
    finally:
      os.close(folder)
  except OSError as e:
    if not new:
      raise
    logging.getLogger(__name__).warning("%s: the folder could not be synced: %s", path, e)


def add(log_root: str, route: str, at: float | None = None, directory: str | None = None) -> dict | None:
  """at: when the screen was tapped, by time.monotonic(). None when no log is being written."""
  ago = 0. if at is None else min(max(time.monotonic() - at, 0.), 10.)
  when = time.time() - ago  # noqa: TID251 -- file times are wall-clock time
  found = place(log_root, route, when)
  if found is None:
    return None
  segment, offset = found
  record = {"v": 1, "id": f"{segment}-{int(offset * 10)}-{secrets.token_hex(4)}", "segment": segment, "offset": offset,
            "epoch": round(when, 1), "state": WAITING, "tries": 0, "sent": []}
  write(record, directory, new=True)
  return record


def read(bookmark: str, directory: str | None = None) -> dict | None:
  if ID.match(bookmark) is None:
    return None
  try:
    with open(os.path.join(directory or BOOKMARK_DIR, f"{bookmark}.json"), encoding="utf-8") as f:
      record = json.load(f)
    split(record["segment"])
    record["offset"], record["epoch"] = float(record["offset"]), float(record["epoch"])
    record["tries"] = int(record.get("tries") or 0)
    record["sent"] = [str(segment) for segment in record.get("sent") or []]
    good = record["id"] == bookmark and isinstance(record["state"], str) and math.isfinite(record["offset"]) and math.isfinite(record["epoch"])
    return record if good else None
  except Exception:     # whatever is in the file: the others must still be read
    return None


def names(directory: str | None = None) -> list[tuple[str, int, int, str]]:
  """(route, minute, tenths of a second, bookmark), the oldest first. Not by the time of day: the clock may have been wrong. The
  name of a route begins with its number."""
  try:
    found = [match for name in os.listdir(directory or BOOKMARK_DIR) if (match := NAME.match(name)) is not None]
  except OSError:
    return []
  return sorted((match["route"], int(match["index"]), int(match["tenths"]), match[1]) for match in found)


def near(segment: str, found: list[tuple]) -> list[tuple]:
  """Those of names() that this minute belongs to."""
  route, index = split(segment)
  return [item for item in found if item[0] == route and -AFTER <= item[1] - index <= BEFORE]


def portions(found: list[tuple]) -> list[list[tuple]]:
  """names() in parts of READ_MAX or a little more, the newest first. A drive stays whole: what went with one bookmark counts for
  the others of it."""
  parts: list[list[tuple]] = [[]]
  for _, drive in reversed([(route, list(items)) for route, items in itertools.groupby(found, lambda item: item[0])]):
    if len(parts[-1]) >= READ_MAX:
      parts.append([])
    parts[-1] = drive + parts[-1]
  return parts


def read_all(directory: str | None = None, found: list[tuple] | None = None) -> list[dict]:
  """The oldest first. found: only these of names()."""
  return [record for *_, bookmark in (names(directory) if found is None else found) if (record := read(bookmark, directory)) is not None]


def remove(bookmark: str, directory: str | None = None) -> bool:
  if ID.match(bookmark) is None:
    return False
  try:
    os.unlink(os.path.join(directory or BOOKMARK_DIR, f"{bookmark}.json"))
  except FileNotFoundError:
    pass
  except OSError:
    return False
  return True


def kept_segments(directory: str | None = None) -> set[str]:
  """What the deleter leaves to the last: the minutes of the newest bookmarks that are not sent yet."""
  kept: set[str] = set()
  count = 0
  for *_, bookmark in reversed(names(directory)):
    record = read(bookmark, directory)
    if record is None or record["state"] not in (WAITING, HELD):
      continue
    kept.update(around(record["segment"]))
    count += 1
    if count == KEPT:
      break
  return kept
