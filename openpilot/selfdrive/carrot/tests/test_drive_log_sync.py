"""drive_log_sync: what is taken from a drive's log, what never is, and where it goes."""
import gzip
import os
import subprocess
import time

import pytest
import zstandard

from openpilot.cereal import log
from openpilot.selfdrive.carrot import drive_log_sync as dls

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
  assert drivelog.run(["off"]) == 0 and not sync.config["enabled"]
  assert drivelog.run(["test"]) == 0 and sync.config["enabled"]
  sync.visibility = lambda repo: "public"
  assert drivelog.run(["test"]) == 1
  assert drivelog.run(["what"]) == 2
