"""drive_log_sync: what is taken from a drive's log, what never is, and where it goes."""
import gzip
import os
import subprocess
import time

import pytest
import zstandard

from openpilot.cereal import log
from openpilot.selfdrive.carrot import b1_log
from openpilot.selfdrive.carrot import drive_log_sync as dls
from openpilot.selfdrive.carrot.b1_can import Frame

ROUTE = "0000000a--0123456789"
PRIVATE = ("hunter2wifi", "KL8SECRETVIN00001", "SomewhereRoad", "HomeAddress", "37.123", "127.456", "dongle0123456789")


def write_log(path, seconds=4, change_at=2.0, start=100.0, cut=False):
  messages = []

  def add(service, t):
    msg = log.Event.new_message()
    msg.logMonoTime = int((start + t) * 1e9)
    part = msg.init(service)
    messages.append(msg)
    return part

  init = add("initData", 0)
  init.gitBranch, init.dongleId, init.wallTimeNanos = "WIP", "dongle0123456789", 1_700_000_000 * 10**9
  entries = init.params.init("entries", 3)
  for entry, (key, value) in zip(entries, (("HighwayMergeAssist", b"1"), ("WifiPassword", b"hunter2wifi"), ("CarVin", b"KL8SECRETVIN00001")),
                                 strict=True):
    entry.key, entry.value = key, value
  params = add("carParams", 0)
  params.carFingerprint, params.carVin = "CHEVROLET_TRAVERSE", "KL8SECRETVIN00001"
  for i in range(int(seconds * 20)):
    t = i * 0.05
    add("carState", t).vEgo = 20.0
    man = add("carrotMan", t)
    man.atcType, man.xTurnInfo, man.xDistToTurn = "fork left", 3, 500 - i
    man.szPosRoadName = man.szTBTMainText = man.routeRoadName = "SomewhereRoad"
    man.routeDestinationName, man.naviPaths, man.xPosLat, man.xPosLon = "HomeAddress", "37.123,127.456", 37.123, 127.456
    navi = add("carrotNavi", t)
    navi.vehicle.latitude, navi.vehicle.roadName = 37.123, "SomewhereRoad"
    navi.laneCurrent.roadCategory, navi.laneCurrent.roadCategoryValid = 1, True
    meta = add("modelV2", t + 0.01).meta
    meta.desireLog = f"ATC:RETRY=1,CD={i}" + (" | #1 start" if t >= change_at else "")
    if t >= change_at:
      meta.laneChangeState, meta.laneChangeDirection = "laneChangeStarting", "left"
  data = b"".join(m.to_bytes() for m in messages)
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(zstandard.compress(data[:-20] if cut else data))


@pytest.fixture
def world(tmp_path):
  remote, root, home = tmp_path / "remote.git", tmp_path / "realdata", tmp_path / "home"
  subprocess.run(["git", "init", "-q", "--bare", str(remote)], check=True)
  home.mkdir()
  root.mkdir()
  sync = dls.Sync(home, str(root), lambda repo: "hidden", lambda repo: str(remote))
  sync._save("config.json", {"repo": "me/logs", "enabled": True})
  return sync, root, remote


def branches(remote):
  return subprocess.run(["git", "--git-dir", str(remote), "for-each-ref", "--format=%(refname:short)"],
                        capture_output=True, text=True, check=True).stdout.split()


def files(remote, branch):
  return subprocess.run(["git", "--git-dir", str(remote), "ls-tree", "--name-only", branch],
                        capture_output=True, text=True, check=True).stdout.split()


def test_rows_hold_the_change_and_nothing_private(tmp_path):
  write_log(tmp_path / "rlog.zst", change_at=2.05)      # not a frame that is kept anyway
  out = tmp_path / "out" / "000.jsonl.gz"
  dls.extract_segment(str(tmp_path / "rlog.zst"), out)
  text = gzip.decompress(out.read_bytes()).decode()
  assert not [word for word in PRIVATE if word in text]
  header, rows = dls.read(out)
  assert header["settings"] == {"HighwayMergeAssist": "1"} and header["car"] == "CHEVROLET_TRAVERSE"
  assert header["rows"] == len(rows) == 20 + 1
  first = next(r for r in rows if r["lcState"] == "laneChangeStarting")
  assert first["t"] == pytest.approx(102.06, abs=0.011)
  assert (first["v"], first["atc"], first["turn"], first["cat"], first["lcDir"]) == (72.0, "fork left", 3, 1, "left")


def test_a_cut_off_log_keeps_what_came_before(tmp_path):
  write_log(tmp_path / "rlog.zst", cut=True)
  dls.extract_segment(str(tmp_path / "rlog.zst"), tmp_path / "o.gz")
  header, rows = dls.read(tmp_path / "o.gz")
  assert header["cut"] == "LogCut" and len(rows) >= 19


def test_one_branch_per_drive_replaced_as_the_drive_grows(world):
  sync, root, remote = world
  write_log(root / f"{ROUTE}--0" / "rlog.zst")
  assert sync.run_once() == 1
  assert sync.run_once() == 0
  write_log(root / f"{ROUTE}--1" / "rlog.zst")
  assert sync.run_once() == 1
  assert branches(remote) == [f"drive/{ROUTE}"]
  assert files(remote, f"drive/{ROUTE}") == ["000.jsonl.gz", "001.jsonl.gz"]
  assert not list(sync.home.glob("git-*"))


def test_a_segment_being_recorded_waits_but_a_stale_lock_does_not(world):
  sync, root, remote = world
  directory = root / f"{ROUTE}--0"
  write_log(directory / "rlog.zst")
  (directory / "rlog.lock").touch()
  assert sync.run_once() == 0 and branches(remote) == []
  old = time.time() - 600
  for path in directory.iterdir():
    os.utime(path, (old, old))
  assert sync.run_once() == 1


@pytest.mark.parametrize("seen", ["public", "unknown"])
def test_nothing_goes_to_a_repository_that_is_not_known_to_be_private(world, seen):
  sync, root, remote = world
  write_log(root / f"{ROUTE}--0" / "rlog.zst")
  sync.visibility = lambda repo: seen
  with pytest.raises(dls.SyncError):
    sync.run_once()
  assert branches(remote) == []


def test_leaving_park_stops_it_and_the_next_stop_finishes(world):
  sync, root, remote = world
  write_log(root / f"{ROUTE}--0" / "rlog.zst")

  def drive():
    raise dls.Stopped
  sync.watch = drive
  with pytest.raises(dls.Stopped):
    sync.run_once()
  assert branches(remote) == []
  sync.watch = lambda: None
  assert sync.run_once() == 1


HEATED_WHEEL = Frame(0x10618099, b"\x80", True, False, 1, 1000)
SECRET = [Frame(address, b"hunter2w", True, False, 1, 1000) for address in
          (0x108F0040, 0x10900040, 0x10912040, 0x10920040,        # Wi-Fi name and password
           0x102C0040, 0x102A0040, 0x10288040, 0x10792040,        # immobilizer, key store, smart key
           0x102AA097, 0x10EC4040, 0x10EC8040)]                   # position, VIN


def write_can(path, frames, cut=False):
  clock, can = log.Event.new_message(), log.Event.new_message()
  clock.logMonoTime = can.logMonoTime = 5 * 10**9
  clock.init("clocks").wallTimeNanos = 1_700_000_005 * 10**9
  setattr(can, b1_log.SERVICE, b1_log.pack(frames, False))
  data = clock.to_bytes() + can.to_bytes()
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_bytes(zstandard.compress(data + (can.to_bytes()[:-9] if cut else b"")))


@pytest.mark.parametrize("cut", [False, True])
def test_the_can_extract_keeps_buttons_and_drops_what_is_secret(tmp_path, cut):
  write_can(tmp_path / "rlog.zst", [*SECRET, HEATED_WHEEL, Frame(0x123, b"\1", False, False, 1, 1000)], cut)
  dls.extract_can(str(tmp_path / "rlog.zst"), tmp_path / "000.lowcan.csv.gz")
  assert gzip.decompress((tmp_path / "000.lowcan.csv.gz").read_bytes()).decode() == "5.000,10618099,80,0\n#wall,1700000000.000\n"


def test_the_can_goes_along_only_while_it_is_switched_on(world, monkeypatch):
  sync, root, remote = world
  write_can(root / f"{ROUTE}--0" / "rlog.zst", [HEATED_WHEEL])
  assert sync.run_once() == 1 and files(remote, f"drive/{ROUTE}") == ["000.jsonl.gz"]
  sync.set_can(True)
  assert sync.config["enabled"] and sync.run_once() == 1       # a drive already sent gets it too
  assert files(remote, f"drive/{ROUTE}") == ["000.jsonl.gz", "000.lowcan.csv.gz"]
  assert sync.run_once() == 0
  now = time.time()
  monkeypatch.setattr(dls.time, "time", lambda: now + dls.CAN_DAYS * 86400 + 1)
  assert not sync.can_left()                                   # ends by itself
  write_can(root / f"{ROUTE}--1" / "rlog.zst", [HEATED_WHEEL])
  assert sync.run_once() == 1
  assert files(remote, f"drive/{ROUTE}") == ["000.jsonl.gz", "000.lowcan.csv.gz", "001.jsonl.gz"]


def test_setup_stays_off_until_the_test_passes(world, monkeypatch):
  sync, _root, remote = world
  run = subprocess.run

  def keygen(command, **kwargs):
    if command[0] != "ssh-keygen":
      return run(command, **kwargs)
    sync.key.write_text("secret")
    sync.key.with_suffix(".pub").write_text("ssh-ed25519 AAAA comma-drive-logs\n")
  monkeypatch.setattr(dls.subprocess, "run", keygen)
  for bad in ("me", "me/..", "me/logs;rm", "-x/y", "https://github.com/me/logs"):
    with pytest.raises(dls.SyncError):
      sync.setup(bad)
  assert sync.setup("me/other") == "ssh-ed25519 AAAA comma-drive-logs"
  assert sync.config == {"repo": "me/other", "enabled": False}
  sync.visibility = lambda repo: "public"
  with pytest.raises(dls.SyncError):
    sync.test()
  assert not sync.config["enabled"]
  sync.visibility = lambda repo: "hidden"
  sync.test()
  assert sync.config["enabled"] and branches(remote) == []     # a dry run


def test_the_command(world, monkeypatch, capsys):
  from openpilot.selfdrive.carrot.server.terminal_commands.custom_commands import drivelog
  sync, _root, _remote = world
  monkeypatch.setattr(dls, "Sync", lambda: sync)
  assert drivelog.run([]) == 0 and "me/logs" in capsys.readouterr().out
  assert drivelog.run(["can", "on"]) == 0 and sync.can_left()
  assert drivelog.run(["can", "off"]) == 0 and not sync.can_left()
  assert drivelog.run(["off"]) == 0 and not sync.config["enabled"]
  assert drivelog.run(["can", "on"]) == 1 and not sync.can_left()
  assert drivelog.run(["test"]) == 0 and sync.config["enabled"]
  sync.visibility = lambda repo: "public"
  assert drivelog.run(["test"]) == 1
  assert drivelog.run(["what"]) == 2
