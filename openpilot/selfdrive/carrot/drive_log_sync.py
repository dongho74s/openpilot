"""Small lane-change extracts of the owner's drives, pushed to the owner's own private GitHub repository.

Off until it is set up on the device (`carrot drivelog setup <owner>/<repo>`, server/terminal_commands). While the car is
off or parked, the finished one-minute segments of the newest drives are read once, a few signals are kept (row() below)
and one branch per drive, drive/<route>, is pushed with a deploy key made on the device: the key opens that one
repository only.

An rlog holds the Wi-Fi password, the VIN, every CAN frame (smart key too) and the position. None of that is taken: the
fields are an explicit list, never a copy of a message, and road, place and destination names are left out. What does
leave: speed, steering, blinkers, neighbours, lane lines, what the navigation asked for, a few settings, and the time.

The owner can add the low-speed CAN the Carrot-B1 board hears for a while (`carrot drivelog can on`, asked for on
2026-12-29 to find the button signals). It ends by itself after CAN_DAYS. Frames known to carry the Wi-Fi name and password,
smart key, immobilizer, VIN or position are dropped (HIDDEN), but a frame nobody has identified yet still goes along.
Nothing is pushed while GitHub shows the repository to the public.
"""
from __future__ import annotations

from collections.abc import Callable
import gzip
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
import urllib.error
import urllib.request

from openpilot.selfdrive.carrot.tuning_advice import extract
from openpilot.selfdrive.controls.lib.laneless_center import center_error

VERSION = 1
HOME = Path("/data/carrot-drive-logs")
REPO_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9-]{0,38}/(?!\.{1,2}$)[A-Za-z0-9._-]{1,100}")
# https://docs.github.com/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints
# SHA256:+DiY3wvvV6TuJJhbpZisF/zLDA0zPMSvHdkr4UvCOqU
KNOWN_HOST = "github.com ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOMqqnkVzrm0SdG6UOoqKLsabgH5C9okWi0dh2l9GKJl\n"

EVERY_MODEL_FRAMES = 4      # 20 Hz model: 5 rows a second, and one more whenever a state below changes
MAX_ROUTES = 10             # newest drives looked at; older ones are never sent
RECORDING_S = 120.0         # a segment still locked and written this recently is being recorded
MIN_AVAILABLE_MB = 400
POLL_S = 60.0
GIT_TIMEOUT_S = 180.0
SETTINGS = (
  "AtcRetryDisabled", "AutoOvertake", "AutoOvertakeNoExpressway", "AutoOvertakeNoNationalRoad",
  "AutoOvertakeNoUrbanExpressway", "AutoTurnControl", "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd",
  "AutoTurnMapChange", "BlinkerLatchedTurn", "HighwayMergeAssist", "LaneChangeBsd", "LaneChangeBsmAbort",
  "LaneChangeDelay", "LaneChangeLeverWait", "LaneChangeMinSpeed", "LaneChangeNeedTorque", "LaneLineCheck",
  "TraversePassNudge", "LanelessCenterGain", "ClampMinDistLane", "LateralTorqueKf", "UseLaneLineSpeed",
)
DISCRETE = ("enabled", "latActive", "gear", "blinkL", "blinkR", "bsdL", "bsdR", "steerPressed", "brake", "gas", "lcState",
            "lcDir", "desire", "obsL", "obsR", "auto", "atc", "turn", "turnCode", "cat", "log")


CAN_DAYS = 14
# (address & 0x3FFE000) >> 12 of gm_global_a_lowspeed_1818125.dbc: remote function and passive entry, key store, position,
# immobilizer, keyless start, airbag key id, fob, door key cylinder, fob programming, VIN
HIDDEN = {0x288, 0x28C, 0x290, 0x2A0, 0x2AA, 0x2AC, 0x2C0, 0x2FE, 0x3A6, 0x718, 0x71C, 0x790, 0x792, 0xA04, 0xEC4, 0xEC8}
HIDDEN_WIFI = range(0x8E0, 0x921)     # network name, password and station data


class Stopped(Exception):
  """The car left P, or the ignition came on."""


class SyncError(Exception):
  """A reason to show the owner."""


# ---- extract ----

def _r(value, digits: int = 2):
  value = round(float(value), digits)
  return value if value == value and abs(value) != float("inf") else None


def _lead(lead) -> list | None:
  return [_r(lead.dRel, 1), _r(lead.yRel, 1), _r(lead.vRel, 1), bool(lead.radar)] if lead.status else None


class Extract:
  def __init__(self):
    self.header: dict = {"v": VERSION}
    self.rows: list[dict] = []
    self.now: dict = {}
    self.frame = 0
    self.last_key = None
    self.first = None

  def add(self, msg) -> None:
    which = msg.which()
    if which == "carState":
      cs = msg.carState
      self.now.update(v=_r(cs.vEgo * 3.6, 1), a=_r(cs.aEgo), angle=_r(cs.steeringAngleDeg, 1),
                      torque=_r(cs.steeringTorque, 1), steerPressed=bool(cs.steeringPressed), gear=str(cs.gearShifter),
                      blinkL=bool(cs.leftBlinker), blinkR=bool(cs.rightBlinker),
                      stalkL=int(cs.leftBlinkerStalkCount), stalkR=int(cs.rightBlinkerStalkCount),
                      bsdL=bool(cs.leftBlindspot), bsdR=bool(cs.rightBlindspot),
                      brake=bool(cs.brakePressed), gas=bool(cs.gasPressed))
    elif which == "selfdriveState":
      self.now["enabled"] = bool(msg.selfdriveState.enabled)
    elif which == "carControl":
      cc = msg.carControl     # curvature asked for and driven, 1/km, + right: does the car follow the plan?
      self.now.update(latActive=bool(cc.latActive), kDes=_r(cc.actuators.curvature * 1e3), kNow=_r(cc.currentCurvature * 1e3))
    elif which == "radarState":
      rs = msg.radarState
      self.now.update(lead=_lead(rs.leadOne), leadL=_lead(rs.leadLeft), leadR=_lead(rs.leadRight))
    elif which == "carrotMan":
      cm = msg.carrotMan      # not szPosRoadName, szTBTMainText, route*Name, xPos*, naviPaths: they say where
      self.now.update(atc=str(cm.atcType), turn=int(cm.xTurnInfo), turnDist=int(cm.xDistToTurn),
                      turnCode=int(cm.nTBTTurnType), turnCodeNext=int(cm.nTBTTurnTypeNext), turnDistNext=int(cm.nTBTDistNext),
                      navi=int(cm.activeCarrot), limit=int(cm.nRoadLimitSpeed), vDes=int(cm.desiredSpeed),
                      vSrc=str(cm.desiredSource), lane=[int(cm.laneEstimate.laneFromLeft),
                                                        int(cm.laneEstimate.laneFromRight), int(cm.laneEstimate.laneCount)])
    elif which == "carrotNavi":
      lane = msg.carrotNavi.laneCurrent
      self.now["cat"] = int(lane.roadCategory) if lane.roadCategoryValid else None
    elif which == "modelV2":
      self._model(msg.logMonoTime * 1e-9, msg.modelV2)
    elif which == "initData" and "wall" not in self.header:
      init = msg.initData
      entries = {entry.key: entry.value for entry in init.params.entries if entry.key in SETTINGS}
      self.header.update(commit=str(init.gitCommit), branch=str(init.gitBranch), wall=init.wallTimeNanos // 10**9,
                         settings={k: bytes(v).decode(errors="replace")[:32] for k, v in entries.items()})
    elif which == "carParams":
      self.header["car"] = str(msg.carParams.carFingerprint)

  def _model(self, t: float, model) -> None:
    meta = model.meta
    row = dict(self.now, lcState=str(meta.laneChangeState), lcDir=str(meta.laneChangeDirection), desire=str(meta.desire),
               lcProb=_r(meta.laneChangeProb), obsL=bool(meta.laneChangeObstacleLeft), obsR=bool(meta.laneChangeObstacleRight),
               okL=bool(meta.laneChangeAvailableLeft), okR=bool(meta.laneChangeAvailableRight),
               auto=bool(meta.laneChangeAutoRequest), wL=_r(meta.laneWidthLeft), wR=_r(meta.laneWidthRight),
               edgeL=_r(meta.distanceToRoadEdgeLeft), edgeR=_r(meta.distanceToRoadEdgeRight), log=str(meta.desireLog))
    if len(model.laneLines) == 4 and all(len(line.y) for line in model.laneLines):
      row["lines"] = [_r(line.y[0]) for line in model.laneLines]
      row["probs"] = [_r(p) for p in model.laneLineProbs]
      error, weight, _ = center_error(model, (self.now.get("v") or 0.0) / 3.6)
      row["center"] = [_r(error), _r(weight)]   # the lane centre from the plan 1 s ahead (m, + right), and how sure
    # the ATC part of desireLog carries counters: only its first word marks a change, the numbered events always do
    parts = row["log"].split(" | ")
    key = tuple(row.get(k) for k in DISCRETE if k != "log") + (parts[0].split("=")[0], tuple(p for p in parts if p[:1] == "#"))
    if self.frame % EVERY_MODEL_FRAMES == 0 or key != self.last_key:
      self.first = t if self.first is None else self.first
      self.rows.append({"t": round(t, 2), **row})
    self.frame += 1
    self.last_key = key

  def lines(self) -> list[dict]:
    """The header, then one row per line. A row holds only what changed since the row before it: see read()."""
    out, before = [dict(self.header, rows=len(self.rows))], {}
    for row in self.rows:
      out.append({k: v for k, v in row.items() if k == "t" or k not in before or before[k] != v})
      before = row
    return out


def read(path: str | Path) -> tuple[dict, list[dict]]:
  """(header, full rows) of an extract, for whoever analyses it."""
  with gzip.open(path, "rt", encoding="utf-8") as f:
    header, *changes = (json.loads(line) for line in f)
  rows, now = [], {}
  for change in changes:
    now = {**now, **change}
    rows.append(now)
  return header, rows


def extract_segment(path: str, out: Path, watch: Callable[[], None] = lambda: None) -> None:
  data = Extract()
  try:
    for count, msg in enumerate(extract.read_events(path)):
      if count % 1000 == 0:
        watch()
      data.add(msg)
  except Stopped:
    raise
  except Exception as error:      # a log cut off by a power loss: keep what came before
    data.header["cut"] = type(error).__name__
  text = "".join(json.dumps(line, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n" for line in data.lines())
  out.parent.mkdir(parents=True, exist_ok=True)
  tmp = out.with_suffix(".tmp")
  tmp.write_bytes(gzip.compress(text.encode(), 9, mtime=0))
  os.replace(tmp, out)


def can_line(t: float, snapshot: bool, frame) -> str | None:
  """'seconds,id,data,snapshot' of a frame that may leave the car, else None. Seconds are those of the extract's rows."""
  base = (frame.address & 0x3FFE000) >> 12
  if not frame.extended or frame.remote or base in HIDDEN or base in HIDDEN_WIFI:
    return None
  return f"{t:.3f},{frame.address:08X},{bytes(frame.data).hex()},{int(snapshot)}\n"


def extract_can(path: str, out: Path, watch: Callable[[], None] = lambda: None) -> None:
  """The low-speed CAN of a segment. The last line, '#wall,<seconds>', added to a row's time gives the clock time."""
  from openpilot.selfdrive.carrot import b1_log
  wall = 0.0

  def events():
    nonlocal wall
    try:
      for count, msg in enumerate(extract.read_events(path)):
        if count % 1000 == 0:
          watch()
        if msg.which() == "clocks":
          wall = msg.clocks.wallTimeNanos / 1e9 - msg.logMonoTime / 1e9
        yield msg
    except extract.LogCut:            # cut off by a power loss: keep what came before
      return
  out.parent.mkdir(parents=True, exist_ok=True)
  tmp = out.with_suffix(".tmp")
  with gzip.open(tmp, "wt", encoding="utf-8") as f:
    for t, snapshot, frame in b1_log.rows(events()):
      if line := can_line(t, snapshot, frame):
        f.write(line)
    f.write(f"#wall,{wall:.3f}\n")
  os.replace(tmp, out)


# ---- the repository ----

def repo_visibility(repo: str) -> str:
  """'hidden' (private, or it does not exist), 'public' or 'unknown', as GitHub answers somebody who is not signed in."""
  request = urllib.request.Request(f"https://api.github.com/repos/{repo}", headers={"User-Agent": "drive-log-sync"})
  try:
    with urllib.request.urlopen(request, timeout=15):
      return "public"
  except urllib.error.HTTPError as error:
    return "hidden" if error.code == 404 else "unknown"
  except (OSError, ValueError):
    return "unknown"


class Sync:
  def __init__(self, home: Path = HOME, root: str = extract.REALDATA, visibility: Callable[[str], str] = repo_visibility,
               url: Callable[[str], str] = lambda repo: f"git@github.com:{repo}.git",
               watch: Callable[[], None] = lambda: None):
    self.home, self.root, self.visibility, self.url, self.watch = home, root, visibility, url, watch
    self.key, self.out = home / "key", home / "out"

  # config.json: {"repo", "enabled"}; state.json: {"pushed": {route: segments}, "at", "error"}
  def _load(self, name: str) -> dict:
    try:
      data = json.loads((self.home / name).read_text())
      return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
      return {}

  def _save(self, name: str, data: dict) -> None:
    tmp = self.home / f"{name}.tmp"
    tmp.write_text(json.dumps(data))
    os.replace(tmp, self.home / name)

  @property
  def config(self) -> dict:
    return self._load("config.json")

  @property
  def state(self) -> dict:
    return self._load("state.json")

  def setup(self, repo: str) -> str:
    """Remembers the repository, still switched off, and returns the public key to register there."""
    if not REPO_RE.fullmatch(repo):
      raise SyncError("저장소를 '계정/저장소' 모양으로 적어 주세요.")
    self.home.mkdir(parents=True, exist_ok=True)
    os.chmod(self.home, 0o700)
    if self.config.get("repo") != repo:
      self._save("state.json", {})
      for path in (self.key, self.key.with_suffix(".pub")):   # GitHub takes a deploy key for one repository only
        path.unlink(missing_ok=True)
    if not self.key.exists():
      subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "comma-drive-logs", "-f", str(self.key)], check=True)
    self._save("config.json", {"repo": repo, "enabled": False})
    return self.key.with_suffix(".pub").read_text().strip()

  def set_enabled(self, enabled: bool) -> None:
    self._save("config.json", {**self.config, "enabled": enabled})

  def set_can(self, on: bool) -> None:
    self._save("config.json", {**self.config, "can_until": time.time() + CAN_DAYS * 86400 if on else 0})

  def can_left(self) -> float:
    """Seconds the low-speed CAN still goes along; 0 when off. A clock set far back does not prolong it."""
    left = float(self.config.get("can_until") or 0) - time.time()
    return left if 0 < left <= CAN_DAYS * 86400 else 0.0

  def git(self, *args: str, cwd: str, index: str | None = None) -> str:
    (self.home / "known_hosts").write_text(KNOWN_HOST)
    env = {
      "PATH": os.environ.get("PATH", "/usr/bin:/bin"), "HOME": cwd, "GIT_CONFIG_GLOBAL": "/dev/null", "GIT_CONFIG_NOSYSTEM": "1",
      "GIT_TERMINAL_PROMPT": "0", "LC_ALL": "C",
      "GIT_AUTHOR_NAME": "comma", "GIT_AUTHOR_EMAIL": "comma@localhost",
      "GIT_COMMITTER_NAME": "comma", "GIT_COMMITTER_EMAIL": "comma@localhost",
      "GIT_SSH_COMMAND": f"ssh -F /dev/null -i {self.key} -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=20 " +
                         f"-o StrictHostKeyChecking=yes -o UserKnownHostsFile={self.home / 'known_hosts'}",
    }
    if index:
      env["GIT_INDEX_FILE"] = index
    with tempfile.TemporaryFile() as output:
      process = subprocess.Popen(["git", *args], cwd=cwd, env=env, stdin=subprocess.DEVNULL, stdout=output,
                                 stderr=subprocess.STDOUT)
      deadline = time.monotonic() + GIT_TIMEOUT_S
      try:
        while process.poll() is None:
          self.watch()
          if time.monotonic() > deadline:
            raise SyncError("GitHub가 제때 답하지 않았습니다.")
          time.sleep(0.1)
      finally:
        if process.poll() is None:
          process.kill()
          process.wait()
      output.seek(0)
      text = output.read().decode(errors="replace").strip()
    if process.returncode:
      if "read only" in text or "read-only" in text:
        raise SyncError("배포 키에 쓰기 권한이 없습니다. GitHub에서 키를 지우고 'Allow write access'를 켜서 다시 등록하세요.")
      if "Permission denied" in text or "not found" in text.lower():
        raise SyncError("GitHub가 키를 받지 않았습니다. 저장소 이름과 등록한 키를 확인하세요.")
      raise SyncError(f"git {args[0]}: {text[-300:]}")
    return text

  def check_private(self, repo: str) -> None:
    seen = self.visibility(repo)
    if seen == "public":
      raise SyncError(f"{repo}가 공개 저장소라 올리지 않습니다. GitHub에서 비공개로 바꾸세요.")
    if seen != "hidden":
      raise SyncError("저장소가 비공개인지 확인하지 못했습니다. 인터넷 연결을 확인하세요.")

  def push(self, directory: Path, branch: str, dry_run: bool = False) -> None:
    """One parentless commit with the directory's files replaces the branch: nothing has to be fetched first."""
    repo = self.config.get("repo", "")
    if not REPO_RE.fullmatch(repo):
      raise SyncError("먼저 저장소를 등록하세요.")
    self.check_private(repo)
    with tempfile.TemporaryDirectory(dir=self.home, prefix="git-") as work:
      self.git("init", "-q", "--bare", ".", cwd=work)
      index = os.path.join(work, "carrot-index")
      self.git(f"--work-tree={directory}", "add", "-A", ".", cwd=work, index=index)
      tree = self.git("write-tree", cwd=work, index=index)
      commit = self.git("commit-tree", tree, "-m", branch, cwd=work)
      self.git("push", "-q", *(["--dry-run"] if dry_run else []), self.url(repo), f"+{commit}:refs/heads/{branch}", cwd=work)

  def test(self) -> None:
    """Checks the way to the repository and, once it works, switches the sync on."""
    with tempfile.TemporaryDirectory(dir=self.home, prefix="test-") as directory:
      (Path(directory) / "README.md").write_text("drive logs: one branch per drive (drive/<route>)\n")
      self.push(Path(directory), "sync-test", dry_run=True)
    self._save("state.json", {k: v for k, v in self.state.items() if not k.startswith("error")})
    self.set_enabled(True)

  # ---- the work ----

  def _recording(self, segment: str) -> bool:
    directory = os.path.join(self.root, segment)
    try:
      if not any(name.endswith(".lock") for name in os.listdir(directory)):
        return False
      newest = max(entry.stat().st_mtime for entry in os.scandir(directory))
    except (OSError, ValueError):
      return True
    return time.time() - newest < RECORDING_S

  def pending(self, route: str, numbers: list[int], suffix: str = "jsonl") -> list[tuple[str, Path]]:
    work = []
    for number in numbers:
      out = self.out / route / f"{number:03d}.{suffix}.gz"
      path = extract.segment_file(self.root, route, number, "rlog")
      if path is not None and not out.exists() and not self._recording(f"{route}--{number}"):
        work.append((path, out))
    return work

  def run_once(self, before_segment: Callable[[], None] = lambda: None) -> int:
    """Extracts and pushes what is new, newest drive first; returns the number of drives pushed."""
    routes = dict(list(extract.list_routes(self.root).items())[:MAX_ROUTES])
    pushed = 0
    for route, numbers in routes.items():
      for path, out in self.pending(route, numbers):
        self.watch()
        before_segment()
        extract_segment(path, out, self.watch)
      for path, out in self.pending(route, numbers, "lowcan.csv") if self.can_left() else []:
        self.watch()
        before_segment()
        extract_can(path, out, self.watch)
      done = sorted(p.name for p in (self.out / route).glob("*.gz"))
      state = self.state
      if done and state.get("pushed", {}).get(route) != len(done):
        for leftover in (self.out / route).glob("*.tmp"):
          leftover.unlink(missing_ok=True)
        self.push(self.out / route, f"drive/{route}")
        kept = {r: n for r, n in state.get("pushed", {}).items() if r in routes}
        self._save("state.json", {"pushed": {**kept, route: len(done)}, "at": int(time.time())})
        pushed += 1
    if self.out.is_dir():
      for old in self.out.iterdir():
        if old.name not in routes:
          shutil.rmtree(old, ignore_errors=True)
    return pushed

  def note_error(self, error: str) -> None:
    self._save("state.json", {**self.state, "error": error, "error_at": int(time.time())})


def ready() -> bool:
  """Manager run condition: set up, tested and switched on."""
  return bool(Sync().config.get("enabled"))


def available_mb() -> float:
  try:
    with open("/proc/meminfo") as f:
      return next(int(line.split()[1]) / 1024 for line in f if line.startswith("MemAvailable:"))
  except (OSError, StopIteration, ValueError):
    return 0.0


def parked_watch() -> Callable[[], None]:
  from openpilot.system.manager.parked import job_allowed
  checked = 0.0

  def watch() -> None:
    nonlocal checked
    if time.monotonic() - checked >= 0.5:
      if not job_allowed():
        raise Stopped
      checked = time.monotonic()

  return watch


def main() -> None:
  from openpilot.selfdrive.carrot.drive_timeline import lowest_priority
  lowest_priority()
  watch = parked_watch()
  sync = Sync(watch=watch)
  for leftover in (*sync.home.glob("git-*"), *sync.home.glob("test-*")):   # of a run the ignition ended
    if time.time() - leftover.stat().st_mtime > 3600:
      shutil.rmtree(leftover, ignore_errors=True)

  def room() -> None:
    while available_mb() < MIN_AVAILABLE_MB:
      watch()
      time.sleep(5.0)

  while True:
    try:
      if ready():
        sync.run_once(room)
    except Stopped:
      pass
    except Exception as error:
      sync.note_error(str(error) if isinstance(error, SyncError) else f"{type(error).__name__}: {error}"[:300])
      time.sleep(4 * POLL_S)     # no network, most often
    time.sleep(POLL_S)


if __name__ == "__main__":
  main()
