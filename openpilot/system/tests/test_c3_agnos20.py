"""scripts/c3_agnos20.py and its hooks in the launcher: one C3 tries AGNOS 20.8, nobody else is affected."""
import ast
import contextlib
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.common.basedir import BASEDIR

SCRIPT = Path(BASEDIR) / "scripts/c3_agnos20.py"
TICI_DIR = Path(BASEDIR) / "openpilot/system/hardware/tici"
OLD, NEW = "19.8-carrot-bt1", "20.8-carrot-bt1"


def manifest(name):
  return {p["name"]: p for p in json.loads((TICI_DIR / name).read_text(encoding="utf-8"))}


def test_manifest_changes_only_kernel_and_system():
  trial, c3, c4 = manifest("agnos-tici-20.json"), manifest("agnos-tici.json"), manifest("agnos.json")
  assert set(trial) == set(c3)
  for name in ("xbl", "xbl_config", "abl", "aop", "devcfg"):
    assert trial[name] == c3[name]  # the bootloader that starts either slot stays the one 19.8 has
  assert trial["system"] == c4["system"]
  assert trial["boot"]["hash_raw"] == "b4663a5133097dd6c0d2afba0526106eee71d0794b732078282ee6e04007dfeb"
  assert trial["boot"]["hash_raw"] not in (c3["boot"]["hash_raw"], c4["boot"]["hash_raw"])
  assert trial["boot"]["url"].endswith(f"/boot-c3-c3clone-{trial['boot']['hash_raw']}.img.xz")


class Device:
  def __init__(self, root, monkeypatch, version=OLD, model="comma tici"):
    spec = importlib.util.spec_from_file_location("c3_agnos20", SCRIPT)
    self.m = m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    self.root, self.calls, self.slot, self.other_version = root, [], "_b" if version == NEW else "_a", OLD
    self.active = self.slot
    for name in ("TRIAL", "LOG", "LOCK", "PACKAGES", "STAGING", "PARAMS", "MODEL", "VERSION", "GPIO", "USB", "PARTITIONS", "BOOT_ID",
                 "PROC", "PARKED", "REPO_LOCK", "AGNOS_LOCK"):
      monkeypatch.setattr(m, name, root / str(getattr(m, name)).lstrip("/"))
    monkeypatch.setattr(m, "REPO", root / "data/openpilot")
    for path in (m.GPIO, m.PARAMS, m.PARTITIONS, m.TRIAL.parent, m.MODEL.parent, m.BOOT_ID.parent, m.PROC, m.REPO / "pydeps",
                 m.PARKED.parent, m.REPO_LOCK.parent):
      path.mkdir(parents=True, exist_ok=True)
    m.MODEL.write_bytes(model.encode() + b"\0")
    self.start(version)
    # 19.8 on the slot 20.8 did not take; only the parts a real slot is checked by
    part = {"name": "boot", "size": 4, "hash_raw": m.hashlib.sha256(b"boot").hexdigest(), "full_check": True}
    (root / "old.json").write_text(json.dumps([part, {"name": "system", "size": 1000, "full_check": False}]))
    monkeypatch.setattr(m, "MANIFESTS", {OLD: root / "old.json", NEW: TICI_DIR / "agnos-tici-20.json"})
    for slot in "ab":
      (m.PARTITIONS / f"boot_{slot}").write_bytes(b"boot and more")
      (m.PARTITIONS / f"system_{slot}").write_bytes(b"s" * 1000 + b"m" * 64 + b"s" * 100)
    monkeypatch.setattr(m, "sudo", self.sudo)
    monkeypatch.setattr(m, "openpilot_python", self.openpilot_python)
    monkeypatch.setattr(m.time, "sleep", self.sleep)
    monkeypatch.setattr(m.time, "monotonic", lambda: self.now)
    self.now, self.on_sleep, self.mount_fails, self.panda_answers, self.on_panda_check = 1000.0, lambda: None, False, True, lambda: None

  def start(self, version, boot_id="first"):
    self.m.VERSION.write_text(version + "\n")
    self.m.BOOT_ID.write_text(boot_id + "\n")
    shutil.rmtree(self.m.GPIO)
    self.m.GPIO.mkdir()

  def trial(self, **trial):
    self.m.save_trial(**trial)

  @property
  def phase(self):
    return self.m.load_trial().get("phase") if self.m.TRIAL.exists() else None

  def sleep(self, seconds):
    self.now += seconds
    if self.m.pids_of("./manager.py"):
      self.parked(self.allowed, self.heard)
    self.on_sleep()

  def parked(self, allowed, heard=True):
    self.allowed, self.heard = allowed, heard
    self.m.PARKED.write_text(json.dumps({"t": self.now, "allowed": allowed, "ignition_heard": heard}))

  def openpilot_python(self, code):
    self.calls.append("DoReboot" if "DoReboot" in code else "listen")
    if "pandaStates" in code:
      self.on_panda_check()
      return self.panda_answers
    return True

  def sudo(self, *args, text=None):
    self.calls.append(" ".join(args) + (f" <{text}" if text else ""))
    out, code = "", 0
    if args[0] == "tee":
      path = Path(args[1])
      if path.name == "export":
        node = path.parent / f"gpio{text}"
        node.mkdir()
        for name, value in (("direction", "in"), ("value", "0")):
          (node / name).write_text(value)
      elif text == "high":
        path.write_text("out")
        (path.parent / "value").write_text("1")
    elif args[:2] == ("abctl", "--boot_slot"):
      out = self.slot
    elif args[:2] == ("abctl", "--set_active"):
      self.active = "_" + "ab"[int(args[2])]
      out = "set lun as boot lun"
    elif args[0] == "mount" and self.mount_fails:
      out, code = "busy", 32
    elif args[0] == "mount":
      Path(args[-1]).mkdir(exist_ok=True)
      (Path(args[-1]) / "VERSION").write_text(self.other_version)
    return subprocess.CompletedProcess(args, code, out)

  def process(self, pid, *cmdline):
    (self.m.PROC / str(pid)).mkdir(exist_ok=True)
    (self.m.PROC / str(pid) / "cmdline").write_bytes(b"\0".join(c.encode() for c in cmdline) + b"\0\0")

  def openpilot(self, onroad="0"):
    self.process(500, "python3", "./manager.py")
    self.process(501, "python3", "./manager.py")
    self.process(600, "openpilot.selfdrive.ui.ui")
    self.process(650, "./pandad", "serial")
    (self.m.PARAMS / "IsOnroad").write_text(onroad)
    self.parked(onroad == "0")


@pytest.fixture
def device(tmp_path, monkeypatch):
  return lambda **kw: Device(tmp_path, monkeypatch, **kw)


def test_pins_19_8_had_are_set_up_once(device):
  d = device(version=NEW)
  assert d.m.setup_pins() == []
  assert (d.m.GPIO / "gpio30/direction").read_text() == "out" and (d.m.GPIO / "gpio30/value").read_text() == "1"
  assert (d.m.GPIO / "gpio32/direction").read_text() == "in"  # pigeond drives the GPS pins
  assert {p.name for p in d.m.GPIO.glob("gpio*")} == {"gpio30", "gpio32", "gpio33", "gpio1264"}
  assert any("restart power_drop_monitor" in c for c in d.calls)
  d.calls.clear()
  assert d.m.setup_pins() == [] and d.calls == []  # a running hub is never touched again


def test_a_pin_that_does_not_appear_is_reported(device, monkeypatch):
  d = device(version=NEW)
  monkeypatch.setattr(d.m, "sudo", lambda *a, **kw: subprocess.CompletedProcess(a, 1, "busy"))
  assert d.m.setup_pins() == ["30", "32", "33", "1264"]


def test_works_and_is_confirmed(device):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0, boot_id="19.8")
  assert d.m.boot() == d.m.UNCONFIRMED and d.m.load_trial()["boots"] == 1
  assert d.m.boot() == d.m.UNCONFIRMED and d.m.load_trial()["boots"] == 1  # restarted openpilot, same boot

  seen = []
  def progress():
    n = len(seen)
    seen.append(n)
    if n == 1:
      d.openpilot()
      shutil.rmtree(d.m.PROC / "650")
    elif n == 5:
      d.process(650, "./pandad", "serial")
    elif n == 8:  # the panda stopped answering and came back between two looks
      shutil.rmtree(d.m.PROC / "650")
      d.process(660, "./pandad", "serial")
    elif n == 10:  # the UI crashed
      shutil.rmtree(d.m.PROC / "600")
      d.process(700, "openpilot.selfdrive.ui.ui")
    assert n < 60
  d.on_sleep = progress
  d.m.watch()
  assert 10 + 12 <= len(seen) <= 10 + 15  # a minute after the last crash
  assert d.calls[-2:] == ["listen", "abctl --set_success"] and d.phase == "confirmed"
  d.start(NEW, "later")
  assert d.m.boot() == 0  # the launcher marks it good as usual from now on
  assert (d.m.GPIO / "gpio30").is_dir()


@pytest.mark.parametrize("missing", ["pandad", "gpio32", "hub off", "answer"])
def test_without_a_panda_or_pins_it_is_never_confirmed(device, missing):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0)
  assert d.m.boot() == d.m.UNCONFIRMED
  d.openpilot()
  (d.m.PARAMS / "PandaSignatures").write_text("left from the last time")
  d.panda_answers = missing != "answer"
  if missing == "pandad":
    shutil.rmtree(d.m.PROC / "650")
  elif missing == "gpio32":
    shutil.rmtree(d.m.GPIO / "gpio32")
  elif missing == "hub off":
    (d.m.GPIO / "gpio30/value").write_text("0")
  ticks = []
  def stop():
    ticks.append(1)
    if len(ticks) == 200:
      d.m.TRIAL.unlink()
  d.on_sleep = stop
  d.m.watch()
  assert "abctl --set_success" not in d.calls


@pytest.mark.parametrize("name", ["500", "600", "650"])
def test_a_program_that_ends_while_the_panda_is_asked_starts_the_minute_again(device, name):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0)
  d.m.boot()
  d.openpilot()
  asked = []
  def ask():
    asked.append(d.now)
    if len(asked) == 1:
      (d.m.PROC / name).rename(d.m.PROC / f"9{name}")
  d.on_panda_check = ask
  d.m.watch()
  assert len(asked) == 2 and asked[1] - asked[0] >= 60 and d.phase == "confirmed"


def test_the_launcher_does_not_undo_off(device):
  d = device(version=NEW)
  d.trial(phase="testing", boots=2, boot_id="before")
  def off():
    d.m.go_back()
    with pytest.raises(d.m.TrialError, match="다른 곳에서"):
      d.m.boot()
  d.m.only_one(off)
  assert d.phase == "returning" and d.active == "_a"


@pytest.mark.parametrize("devnull", [os.devnull, "/nonexistent/null"])
def test_a_closed_terminal_does_not_stop_the_way_back(device, monkeypatch, devnull):
  monkeypatch.setattr(sys, "stdout", sys.stdout)
  monkeypatch.setattr(os, "devnull", devnull)
  def broken(*args, **kwargs):
    raise BrokenPipeError
  monkeypatch.setattr("builtins.print", broken)
  d = device(version=NEW)
  d.trial(phase="testing", boots=3, boot_id="before")
  assert d.m.boot() == d.m.REBOOT and d.active == "_a"
  d.m.off()
  assert d.phase == "returning" and d.calls[-1] == "reboot"


def test_turning_it_off_wins_over_confirming(device):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0)
  d.m.boot()
  d.openpilot()
  d.on_panda_check = d.m.go_back  # "off" from another terminal while the watch listens to the panda
  d.m.watch()
  assert d.phase == "returning" and d.active == "_a" and "abctl --set_success" not in d.calls


def test_three_starts_without_confirmation_go_back(device):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0, boot_id="19.8")
  packages = ("raylib", "pyray", "comma_deps_raylib-6.0.0.1.post103.dist-info", "serial")
  for name in packages:
    (d.m.REPO / "pydeps" / name).mkdir()
  for n in range(3):
    d.start(NEW, f"boot{n}")
    assert d.m.boot() == d.m.UNCONFIRMED
  assert d.active == "_b"
  d.start(NEW, "boot3")
  assert d.m.boot() == d.m.REBOOT
  assert d.active == "_a" and d.phase == "returning"  # the updater leaves that slot alone until 19.8 runs
  assert len(list((d.m.REPO / "pydeps").iterdir())) == len(packages)  # 20.8 still runs until the reboot
  d.start(OLD, "back")
  shutil.rmtree(d.m.REPO / "pydeps/raylib")  # an earlier start was cut short here
  assert d.m.boot() == 0 and not d.m.TRIAL.exists() and not d.m.PACKAGES.exists()
  assert [p.name for p in (d.m.REPO / "pydeps").iterdir()] == ["serial"]  # 19.8 uses its own raylib again


def test_once_19_8_is_selected_the_device_is_restarted(device, monkeypatch):
  d = device(version=NEW)
  d.trial(phase="testing", boots=3, boot_id="before")
  real = d.m.save_trial
  def save(**trial):
    if trial["phase"] == "returning":
      raise OSError("no space")
    real(**trial)
  monkeypatch.setattr(d.m, "save_trial", save)
  assert d.m.boot() == d.m.REBOOT and d.active == "_a" and d.m.TRIAL.exists()


@pytest.mark.parametrize("problem", ["mount", "no VERSION", "short partition"])
def test_a_read_error_is_not_taken_for_another_image(device, monkeypatch, problem):
  d = device(version=NEW)
  d.trial(phase="testing", boots=3, boot_id="before")
  if problem == "mount":
    d.mount_fails = True
  elif problem == "short partition":
    (d.m.PARTITIONS / "boot_a").write_bytes(b"bo")
  else:
    real = d.sudo
    def sudo(*args, **kw):
      result = real(*args, **kw)
      if args[0] == "mount":
        (Path(args[-1]) / "VERSION").unlink()
      return result
    monkeypatch.setattr(d.m, "sudo", sudo)
  with pytest.raises((d.m.TrialError, OSError)) as e:  # the launcher does not mark the slot good
    d.m.boot()
  assert not isinstance(e.value, d.m.NotOld) and d.active == "_b" and d.phase == "testing"

  d.mount_fails = False
  (d.m.PARTITIONS / "boot_a").write_bytes(b"boot and more")
  monkeypatch.setattr(d.m, "sudo", d.sudo)
  d.start(NEW, "next")
  assert d.m.boot() == d.m.REBOOT and d.active == "_a"


@pytest.mark.parametrize("broken", ["boot", "system", "19.8 did not start"])
def test_20_8_is_kept_when_nothing_else_starts(device, broken):
  d = device(version=NEW)
  d.trial(phase="testing", boots=3, boot_id="before")
  if broken == "boot":
    (d.m.PARTITIONS / "boot_a").write_bytes(b"something else")
  elif broken == "system":
    d.other_version = NEW
  else:
    d.m.go_back()
    d.active = "_b"  # the bootloader gave up on it
    assert d.m.boot() == d.m.UNCONFIRMED  # openpilot was only restarted
    d.start(NEW, "again")
  assert d.m.boot() == 0
  assert d.active == "_b" and d.phase == "confirmed"
  (d.m.PARTITIONS / "boot_a").write_bytes(b"boot and more")
  d.other_version = OLD
  d.m.off()  # that slot failed once, so 19.8 is installed again rather than started again
  assert d.active == "_b" and not d.m.TRIAL.exists() and d.calls[-1] == "reboot"


@pytest.mark.parametrize("content", ['{"phase": "testing", "boots": 1, "boot_id": "20.8"}', '{"phase": "confirmed"}',
                                     '{"phase": "returning", "boot_id": "20.8"}', "", "[]", "{"])
def test_19_8_starting_again_ends_the_trial(device, content):
  d = device(version=OLD)
  d.m.TRIAL.write_text(content)
  assert d.m.boot() == 0
  assert not d.m.TRIAL.exists() and d.calls == []


@pytest.mark.parametrize("content", ["", "[]", "{", '{"phase": "?"}'])
def test_an_unreadable_trial_is_not_confirmed(device, content):
  d = device(version=NEW)
  d.m.TRIAL.write_text(content)
  assert d.m.boot() == d.m.UNCONFIRMED and d.phase == "testing"


@pytest.mark.parametrize("missing", ["MODEL", "VERSION", "BOOT_ID"])
def test_an_unreadable_device_is_not_confirmed(device, missing):
  d = device(version=NEW)
  d.trial(phase="testing", boots=0)
  getattr(d.m, missing).unlink()
  with pytest.raises((d.m.TrialError, OSError)):
    d.m.boot()
  assert d.phase == "testing"


def test_a_trial_that_cannot_be_read_now_is_kept(device, monkeypatch):
  d = device(version=OLD)
  d.trial(phase="testing", boots=0, boot_id="first")
  d.m.TRIAL.chmod(0)
  try:
    with pytest.raises(OSError):
      d.m.boot()
    assert d.m.TRIAL.exists()
  finally:
    d.m.TRIAL.chmod(0o644)
  assert d.m.boot() == 0 and d.phase == "testing"


def test_19_8_that_never_ran_20_8_keeps_its_packages(device):
  d = device(version=OLD)
  (d.m.REPO / "pydeps/comma_deps_raylib-6.0.0.1.post103.dist-info").mkdir()
  d.trial(phase="testing", boots=0, boot_id="first")
  assert d.m.boot() == 0 and list((d.m.REPO / "pydeps").iterdir())


@pytest.mark.parametrize("unreadable", ["VERSION", "TRIAL"])
def test_off_changes_nothing_when_it_cannot_tell(device, unreadable):
  d = device(version=NEW)
  d.trial(phase="confirmed")
  path = getattr(d.m, unreadable)
  path.chmod(0)
  try:
    with pytest.raises(OSError):
      d.m.off()
    assert d.calls == [] and d.m.TRIAL.exists() and d.active == "_b"
  finally:
    path.chmod(0o644)


def test_the_exit_code_survives_a_closed_pipe():
  code = f"import importlib.util as u, sys; s = u.spec_from_file_location('c', {str(SCRIPT)!r}); m = u.module_from_spec(s); s.loader.exec_module(m); " \
         "sys.stdin.read(); m.say('x' * 100000); m.say('y'); sys.exit(m.REBOOT)"
  with subprocess.Popen([sys.executable, "-c", code], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as process:
    process.stdout.close()
    process.stdin.close()
    assert process.wait(20) == 11


def test_without_a_trial_20_8_only_gets_its_pins(device):
  # Turned off with nothing to go back to, or 20.8 from elsewhere: the launcher installs 19.8 as it always did.
  d = device(version=NEW)
  for n in range(6):
    d.start(NEW, f"boot{n}")
    assert d.m.boot() == 0 and not d.m.TRIAL.exists()
  assert (d.m.GPIO / "gpio30").is_dir() and d.active == "_b"


@pytest.mark.parametrize("model", ["comma tizi", "comma mici", ""])
def test_other_devices_are_left_alone(device, monkeypatch, model):
  d = device(version=NEW, model=model)
  for arguments in (["on"], ["off"], ["off", "--now"]):
    monkeypatch.setattr(d.m.sys, "argv", ["c3_agnos20.py", *arguments])
    assert d.m.main() == 1
  with pytest.raises(d.m.TrialError):
    d.m.boot()
  assert d.calls == [] and not list(d.m.GPIO.iterdir()) and not d.m.LOCK.exists()  # the shutdown timer waits for LOCK


@pytest.fixture
def install(monkeypatch):
  def fake(d, reachable=True, installs=True, switches=True, during=lambda: None, before=lambda: None):
    d.urls, d.runs = [], []
    def urlopen(request, timeout):
      d.urls.append(request.full_url)
      before()
      if not reachable:
        raise OSError("offline")
      return open(os.devnull)
    def run(command, **kw):
      d.runs.append(command[2:])
      assert command[-1] == str(TICI_DIR / "agnos-tici-20.json") and "--verify" in command
      assert d.phase == "testing"  # on record before the slot changes
      d.active = "_b"
      return subprocess.CompletedProcess(command, 0 if switches else 1)
    class Installer:
      def __init__(self, command, **kw):
        d.runs.append(command[2:])
        assert command[-1] == str(TICI_DIR / "agnos-tici-20.json") and not d.m.TRIAL.exists()
        self.waits, self.ended = 0, False
      def wait(self, timeout=None):
        self.waits += 1
        if self.waits == 1:
          during()
        if not self.ended and (self.waits < 4 or not d.m.pids_of("./manager.py")):
          assert timeout and self.waits < 9
          raise subprocess.TimeoutExpired("agnos.py", timeout)
        return 0 if installs else 1
      def terminate(self):
        self.ended = True
    monkeypatch.setattr(d.m.subprocess, "Popen", Installer)
    monkeypatch.setattr(d.m.urllib.request, "urlopen", urlopen)
    monkeypatch.setattr(d.m.subprocess, "run", run)
    monkeypatch.setattr(d.m.shutil, "disk_usage", lambda path: shutil._ntuple_diskusage(9e9, 1e9, 8e9))
  return fake


def overlay(d, finalized=True, git_changed=False, backup=False):
  git, waiting = d.m.REPO / ".git", d.m.STAGING / "finalized/.overlay_consistent"
  (git / "refs").mkdir(parents=True)
  (git / "refs/head").touch()
  waiting.parent.mkdir(parents=True)
  (d.m.REPO / ".overlay_init").touch()
  for path in (git / "refs/head", git / "refs", git):
    os.utime(path, (1, 1))
  if git_changed:
    os.utime(git / "refs/head")
    os.utime(d.m.REPO / ".overlay_init", (2, 2))
  if backup:
    (d.m.STAGING / "old_openpilot").mkdir()
  if finalized:
    waiting.touch()
  return waiting


@pytest.mark.parametrize(("state", "waits"), [
  ({}, True), ({"finalized": False}, False), ({"backup": True}, False),
  ({"git_changed": True}, False),  # left behind on every device that is updated with git
])
def test_update_waits_as_the_launcher_sees_it(device, state, waits):
  d = device(version=OLD)
  assert not d.m.update_waits()
  overlay(d, **state)
  assert d.m.update_waits() is waits
  bash = shutil.which("bash")
  source = (Path(BASEDIR) / "launch_chffrplus.sh").read_text(encoding="utf-8")
  start = source.index('  if [ -f "${DIR}/.overlay_init" ]; then')
  source = source[start:source.index('\n  fi\n', start) + 6].replace("/data/safe_staging", str(d.m.STAGING))
  source = source.replace("mv ", "echo WAITS mv ").replace("exec ", "echo ").replace("cd ", "echo ")
  result = subprocess.run([bash, "-c", source], env={**os.environ, "DIR": str(d.m.REPO), "STAGING_ROOT": str(d.m.STAGING)}, capture_output=True, text=True)
  assert ("WAITS" in result.stdout) is waits, result.stdout + result.stderr


def test_on(device, install):
  d = device(version=OLD)
  d.openpilot()
  install(d)
  d.m.on()
  assert d.active == "_b" and d.phase == "testing" and d.calls[-2:] == ["DoReboot", "reboot"]
  assert len(d.urls) == 2 and [r[:-1] for r in d.runs] == [[], ["--verify"]]
  # The mark of an earlier 19.8 on that slot is gone, nothing else changed.
  assert (d.m.PARTITIONS / "system_b").read_bytes() == b"s" * 1000 + b"\0" * 64 + b"s" * 100
  assert (d.m.PARTITIONS / "system_a").read_bytes() == b"s" * 1000 + b"m" * 64 + b"s" * 100

  assert d.m.boot() == 0 and d.phase == "testing"  # openpilot restarted before the device
  with pytest.raises(d.m.TrialError, match="이미 설치"):
    d.m.on()
  d.m.off()  # changed their mind
  assert d.active == "_a" and not d.m.TRIAL.exists()


@pytest.mark.parametrize("problem", ["offline", "install", "switch", "starts driving", "ignition", "ignition on", "other kernel", "slot", "no manager",
                                     "no IsOnroad", "no boot id", "updating", "update waits", "update came", "update starts", "no ignition signal",
                                     "restart asked", "openpilot restarts"])
def test_on_leaves_19_8_selected_when_anything_fails(device, install, problem):
  d = device(version=OLD)
  if problem != "no manager":
    d.openpilot()
  if problem == "ignition on":  # and too hot to start
    d.parked(False)
  if problem == "no IsOnroad":
    (d.m.PARAMS / "IsOnroad").unlink()
  if problem == "other kernel":
    (d.m.PARTITIONS / "boot_a").write_bytes(b"something else")
  if problem == "slot":
    d.slot = "?"
  if problem == "no boot id":
    d.m.BOOT_ID.unlink()
  if problem == "updating":
    (d.m.PARAMS / "UpdaterState").write_text("downloading...")
  if problem == "no ignition signal":  # without a panda it reads as off
    d.parked(True, heard=False)
  if problem == "restart asked":
    (d.m.PARAMS / "DoReboot").write_text("1")
  waiting = overlay(d, finalized=problem == "update waits")
  def before():
    if problem == "update starts":
      (d.m.PARAMS / "UpdaterState").write_text("downloading...")
  def during():
    if problem == "openpilot restarts":
      shutil.rmtree(d.m.PROC)
      d.m.PROC.mkdir()
    if problem == "starts driving":
      d.openpilot(onroad="1")
    if problem == "ignition":
      d.parked(False)
    if problem == "update came":
      waiting.touch()
  install(d, reachable=problem != "offline", installs=problem != "install", switches=problem != "switch", during=during, before=before)
  with pytest.raises((d.m.TrialError, OSError)):
    d.m.on()
  assert "reboot" not in d.calls and not d.m.TRIAL.exists() and d.active == "_a"
  assert len(d.runs) == {"install": 1, "starts driving": 1, "ignition": 1, "update came": 1, "openpilot restarts": 1, "switch": 2}.get(problem, 0)
  untouched = (d.m.PARTITIONS / "system_b").read_bytes() == (d.m.PARTITIONS / "system_a").read_bytes()
  assert untouched is not bool(d.runs)


def test_on_and_off_refuse_while_driving(device):
  d = device(version=NEW)
  d.openpilot(onroad="1")
  for command in (d.m.on, d.m.off):
    with pytest.raises(d.m.TrialError, match="주행 중"):
      command()
  assert d.calls == []


@pytest.mark.parametrize("manager", [True, False])
def test_off_refuses_while_the_car_is_on(device, manager):
  d = device(version=NEW)
  if manager:
    d.openpilot()
  d.trial(phase="confirmed")
  d.parked(False)
  for hung in (False, True):
    with pytest.raises(d.m.TrialError, match="주차"):
      d.m.off(hung=hung)
  assert d.calls == [] and d.phase == "confirmed"


@pytest.mark.parametrize("says", ["stopped", "nothing", "broken", "no ignition signal"])
def test_a_manager_that_hangs_or_finds_no_panda_does_not_keep_from_going_back(device, says):
  d = device(version=NEW)
  d.openpilot()
  d.trial(phase="confirmed")
  if says == "stopped":
    d.now += 5
  elif says == "nothing":
    d.m.PARKED.unlink()
  elif says == "broken":
    d.m.PARKED.write_text("[]")
  else:
    d.parked(True, heard=False)
  d.m.off()
  assert d.active == "_a" and d.phase == "returning"


@pytest.mark.parametrize("later", [1, 600])
@pytest.mark.parametrize("left", ["in a drive", "in P, then driven on"])
def test_going_back_does_not_restart_a_car_whose_manager_ended_in_a_drive(device, left, later):
  d = device(version=NEW)
  d.trial(phase="confirmed")
  (d.m.PARAMS / "IsOnroad").write_text("1")
  d.parked(left != "in a drive")
  if left != "in a drive":
    d.process(700, d.m.CONTROLS)  # not ended with the manager
  d.now += later  # nobody looks at the car since then
  with pytest.raises(d.m.TrialError, match="전원을 껐다 켠 뒤"):
    d.m.off()
  assert d.calls == [] and d.active == "_b" and d.phase == "confirmed"
  if later == 1 and left == "in a drive":
    return  # still known to drive, which also stops --now
  d.m.off(hung=True)  # over SSH only
  assert d.active == "_a" and d.phase == "returning" and "reboot" not in d.calls and "DoReboot" not in d.calls


def test_a_manager_that_hangs_is_not_confirmed(device):
  d = device(version=NEW)
  d.trial(phase="testing", boots=1, boot_id="first")
  d.openpilot()
  start = d.now
  def silent():
    d.m.PARKED.unlink(missing_ok=True)
    if d.now - start > 300:
      raise KeyboardInterrupt
  d.on_sleep = silent
  with pytest.raises(KeyboardInterrupt):
    d.m.watch()
  assert d.phase == "testing" and not any("--set_success" in call for call in d.calls)


def test_a_manager_that_hangs_while_it_stops_does_not_keep_it_on(device):
  d = device(version=NEW)
  d.openpilot()
  d.trial(phase="confirmed")
  d.on_sleep = lambda: d.m.PARKED.unlink(missing_ok=True)
  d.m.off()
  assert d.calls[-2:] == ["DoReboot", "reboot"]


@contextlib.contextmanager
def git_runs(d):
  with d.m.REPO_LOCK.open("w") as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    yield f


def test_an_update_from_the_web_settings_is_waited_for(device):
  d = device(version=OLD)
  d.openpilot()
  with git_runs(d) as f:
    start = d.now
    with pytest.raises(d.m.TrialError, match="업데이트나 오픈파일럿 시작이 진행 중"):
      d.m.only_one(lambda: pytest.fail("ran"), d.m.no_git)
    assert 30 <= d.now - start < 35
    d.on_sleep = lambda: fcntl.flock(f, fcntl.LOCK_UN)  # only looked for one
    def again():
      fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    with pytest.raises(BlockingIOError):  # and none starts meanwhile
      d.m.only_one(again, d.m.no_git)
    again()


@pytest.mark.parametrize("manager", [True, False])
def test_a_start_that_hangs_does_not_keep_from_going_back(device, monkeypatch, manager):
  d = device(version=NEW)
  d.trial(phase="testing", boots=1)
  if manager:  # hangs in its preparations, with IsOnroad from before the reboot
    d.openpilot(onroad="1")
    d.m.PARKED.unlink()
    d.on_sleep = lambda: d.m.PARKED.unlink(missing_ok=True)
  with git_runs(d):  # launch_chffrplus.sh holds it until the manager is up. It may also be an update
    monkeypatch.setattr(d.m.sys, "argv", ["c3_agnos20.py", "off"])
    assert d.m.main() == 1 and d.calls == [] and "off --now" in d.m.LOG.read_text()
    monkeypatch.setattr(d.m.sys, "argv", ["c3_agnos20.py", "off", "--now"])
    assert d.m.main() == 0
  assert d.active == "_a" and d.phase == "returning"


def test_the_car_does_not_shut_down_during_the_installation(device):
  from openpilot.system.hardware.automatic_shutdown import agnos_trial_running
  d = device(version=OLD)
  def running():
    return agnos_trial_running(d.m.LOCK, d.m.PROC)
  assert not running()
  d.process(os.getpid(), "python3", "scripts/c3_agnos20.py", "on")
  assert d.m.only_one(running)
  d.process(os.getpid(), "/usr/local/venv/bin/python3", "/data/openpilot/scripts/c3_agnos20.py", "on")
  assert d.m.only_one(running)
  d.process(os.getpid(), "python3", "c3_agnos20.py", "on")
  assert d.m.only_one(running)
  for other in (["bash", "another"], ["python3", "scripts/c3_agnos20.py", "off"], ["python3", "scripts/c3_agnos20.py"]):
    d.process(os.getpid(), *other)
    assert not running()
  shutil.rmtree(d.m.PROC / str(os.getpid()))
  assert not running()


def test_a_report_hides_addresses_and_the_vin(device, monkeypatch, capsys):
  d = device(version=NEW)
  journal = "\n".join(["network failed to reach 192.0.2.53", "[2001:db8::7]:443 timed out", "aa:bb:cc:dd:ee:ff failed",
                       "https://me:secret@example.com/x.git failed", "car 1G1FAKE0000000001 failed", "std::thread failed at 10:20:30",
                       "https://example.com/status?token=hidden1&x=2 failed", "GET /a?key=hidden2 failed"])
  monkeypatch.setattr(d.m, "sudo", lambda *a, **kw: subprocess.CompletedProcess(a, 0, journal if a[0] == "journalctl" else "_b"))
  d.m.log("20.8로 켜졌어요 (10.0.0.5)")
  capsys.readouterr()
  d.m.status()
  text = capsys.readouterr().out
  for private in ("192.0.2", "2001", "db8", "aa:bb", "ee:ff", "secret", "1G1FAKE", "10.0.0", "hidden"):
    assert private not in text
  assert "example.com" in text and "std::thread failed at 10:20:30" in text and NEW in text and "20.8로 켜졌어요" in text


@pytest.mark.parametrize("line", ["https://example.com/a?signature={}&token=hidden failed", "https://{}:hidden@example.com/a failed"])
def test_a_report_hides_what_starts_before_the_part_it_shows(device, monkeypatch, capsys, line):
  d = device(version=NEW)
  journal = line.format("x" * 300)
  monkeypatch.setattr(d.m, "sudo", lambda *a, **kw: subprocess.CompletedProcess(a, 0, journal if a[0] == "journalctl" else "_b"))
  d.m.status()
  text = capsys.readouterr().out
  assert "hidden" not in text and "xxx" not in text and "example.com/a" in text and "failed" in text


def test_an_error_nobody_expected_is_kept_in_the_log(device, monkeypatch):
  d = device(version=OLD)
  monkeypatch.setattr(d.m, "on", lambda: json.loads("{"))
  monkeypatch.setattr(d.m.sys, "argv", ["c3_agnos20.py", "on"])
  assert d.m.main() == 1 and "JSONDecodeError" in d.m.LOG.read_text()


@pytest.mark.parametrize("ends", [True, False])
def test_off_waits_for_an_installer_that_outlived_the_script(device, ends):
  d = device(version=OLD)
  d.openpilot()
  d.trial(phase="testing", boots=0)
  with d.m.AGNOS_LOCK.open("w") as f:  # agnos.py --verify, between two tries to switch slots
    fcntl.flock(f, fcntl.LOCK_EX)
    def switched():
      if ends:
        d.active = "_b"
        fcntl.flock(f, fcntl.LOCK_UN)
    d.on_sleep = switched
    if ends:
      d.m.off()
    else:
      with pytest.raises(d.m.TrialError, match="설치하는 중"):
        d.m.off()
  assert d.phase == (None if ends else "testing") and d.active == "_a"
  assert ends or not any("--set_active" in call for call in d.calls)


def test_off_waits_for_the_updater(device):
  d = device(version=NEW)
  d.openpilot()
  d.trial(phase="confirmed")
  (d.m.PARAMS / "UpdaterState").write_text("downloading...")
  with pytest.raises(d.m.TrialError, match="업데이트가 진행 중"):
    d.m.off()
  shutil.rmtree(d.m.PROC)
  d.m.PROC.mkdir()
  d.process(800, d.m.UPDATED)  # not ended with the manager
  with pytest.raises(d.m.TrialError, match="업데이트가 진행 중"):
    d.m.off()
  shutil.rmtree(d.m.PROC)  # left over from before, nothing runs
  d.m.PROC.mkdir()
  d.m.off()
  assert d.active == "_a"


@pytest.mark.parametrize("meanwhile", ["drives", "updates"])
def test_off_looks_again_after_it_waited(device, meanwhile):
  d = device(version=NEW)
  d.openpilot()
  d.trial(phase="confirmed")
  with d.m.AGNOS_LOCK.open("w") as f:
    fcntl.flock(f, fcntl.LOCK_EX)
    def goes_on():
      if meanwhile == "drives":
        d.openpilot(onroad="1")
      else:
        (d.m.PARAMS / "UpdaterState").write_text("downloading...")
      fcntl.flock(f, fcntl.LOCK_UN)
    d.on_sleep = goes_on
    with pytest.raises(d.m.TrialError, match="주행 중" if meanwhile == "drives" else "업데이트가 진행 중"):
      d.m.off()
  assert d.calls == [] and d.active == "_b" and d.phase == "confirmed"


def test_off_uses_the_19_8_that_is_still_there(device):
  # Also from a terminal when openpilot never came up, whatever IsOnroad was left at.
  d = device(version=NEW)
  (d.m.PARAMS / "IsOnroad").write_text("1")
  d.trial(phase="confirmed")
  d.m.off()
  assert d.active == "_a" and d.phase == "returning" and d.calls[-1] == "reboot"


@pytest.mark.parametrize("when", ["before", "while waiting"])
def test_a_car_that_just_started_is_not_restarted(device, monkeypatch, when):
  d = device(version=NEW)
  d.openpilot()
  d.trial(phase="confirmed")
  if when == "before":
    real = d.m.set_active
    monkeypatch.setattr(d.m, "set_active", lambda slot: (real(slot), d.openpilot(onroad="1")))
  else:
    d.on_sleep = lambda: d.openpilot(onroad="1")
  d.m.off()
  assert d.active == "_a" and "reboot" not in d.calls and ("DoReboot" in d.calls) is (when != "before")


def test_off_installs_19_8_again_when_the_other_slot_cannot_be_used(device):
  d = device(version=NEW)
  d.trial(phase="confirmed")
  d.other_version = NEW
  d.m.off()
  assert d.active == "_b" and not d.m.TRIAL.exists() and d.calls[-1] == "reboot"
  d.calls.clear()
  d.other_version = OLD  # half written
  with d.m.AGNOS_LOCK.open("w") as f:  # agnos.py --swap
    fcntl.flock(f, fcntl.LOCK_EX)
    with pytest.raises(d.m.TrialError, match="설치하는 중"):
      d.m.off()
  assert d.calls == [] and d.active == "_b"


@pytest.mark.skipif(sys.platform != "linux", reason="only Linux ends a child with its parent")
def test_the_installer_ends_with_the_script():
  code = f"import importlib.util as u, subprocess; s = u.spec_from_file_location('c', {str(SCRIPT)!r}); m = u.module_from_spec(s); " \
         "s.loader.exec_module(m); p = subprocess.Popen(['sleep', '60'], preexec_fn=m.end_with_parent); print(p.pid, flush=True); p.wait()"
  with subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, text=True) as process:
    child = Path(f"/proc/{process.stdout.readline().strip()}/stat")
    process.kill()
    process.wait()
  end = time.monotonic() + 5
  while child.exists() and child.read_text().split()[2] != "Z" and time.monotonic() < end:
    time.sleep(0.05)
  assert not child.exists() or child.read_text().split()[2] == "Z"


def test_on_and_off_do_not_run_together(device):
  d = device(version=OLD)
  def second():
    with pytest.raises(d.m.TrialError, match="다른 곳에서"):
      d.m.only_one(lambda: pytest.fail("ran"))
    d.calls.append("tried")
  d.m.only_one(second)
  assert d.calls == ["tried"]


VERSION_READS = 5  # in launch_env.sh and agnos_init


@pytest.mark.parametrize(("model", "version", "trial", "code", "expected"), [
  ("comma tizi", NEW, True, 0, ["success"]),
  ("comma mici", NEW, True, 0, ["success"]),
  ("comma mici", OLD, True, 0, ["success", "agnos.json"]),
  ("comma tici", OLD, False, 0, ["success"]),                   # every C3 that never tried it
  # 19.8 never leads to 20.8, whatever is left of a trial and whether or not the script works
  ("comma tici", OLD, True, 0, ["boot", "success"]),
  ("comma tici", OLD, True, 1, ["boot", "success"]),
  ("comma tici", OLD, True, 10, ["boot", "success"]),
  ("comma tici", NEW, True, 10, ["boot", "watch"]),             # not marked good yet
  ("comma tici", NEW, True, 0, ["boot", "success"]),
  ("comma tici", NEW, True, 1, ["boot", "watch"]),              # the script itself failed
  ("comma tici", NEW, True, 127, ["boot", "watch"]),
  ("comma tici", NEW, True, 11, ["boot", "no reboot", "reboot"]),
  ("comma tici", NEW, False, 0, ["boot", "success", "agnos-tici.json"]),  # turned off, 19.8 must be downloaded
  ("comma tici", NEW, False, 1, ["boot", "success", "agnos-tici.json"]),
])
@pytest.mark.parametrize("passed_on", ["", "19.8-carrot-bt1"])
def test_launcher(tmp_path, model, version, trial, code, expected, passed_on):
  if passed_on and expected != ["boot", "watch"]:
    pytest.skip("AGNOS_VERSION from outside wins, as before, unless 20.8 is being tried")
  assert launch(tmp_path, model, version, trial, code, passed_on) == expected


@pytest.mark.parametrize("read", range(VERSION_READS))
def test_launcher_keeps_19_8_when_one_read_of_the_version_fails(tmp_path, read):
  assert launch(tmp_path, "comma tici", NEW, True, 10, fails=read) == ["boot", "watch"]


def launch(tmp_path, model, version, trial, code, passed_on="", fails=None):
  bash = shutil.which("bash")
  if bash is None:
    pytest.skip("bash is unavailable")
  env_source = (Path(BASEDIR) / "launch_env.sh").read_text(encoding="utf-8")
  source = (Path(BASEDIR) / "launch_chffrplus.sh").read_text(encoding="utf-8")
  source = source[source.index("function agnos_init {"):source.index("function start_carrot_recovery {")]
  for path in ("/VERSION", "/AGNOS", "/sys/firmware/devicetree/base/model", "/data/"):
    env_source, source = (s.replace(f" {path}", f" {tmp_path}{path}").replace(f'"{path}', f'"{tmp_path}{path}').replace(f":-{path}", f":-{tmp_path}{path}")
                          for s in (env_source, source))
  for name, text in (("VERSION", version + "\n"), ("AGNOS", ""), ("sys/firmware/devicetree/base/model", model + "\0")):
    (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
    (tmp_path / name).write_text(text)
  (tmp_path / "data/hlpilot").mkdir(parents=True)
  if trial:
    (tmp_path / "data/hlpilot/agnos20-c3").touch()
  harness = """
DIR="$PWD"; PYDEPS="$DIR/pydeps"
say() { echo "$1" >> calls; }
sudo() {
  case "$*" in
    "abctl --set_success") say success ;;
    reboot) if grep -q "no reboot" calls; then say reboot; exit 0; fi; say "no reboot"; return 1 ;;  # works the second time
  esac
}
ensure_agnos_update_dependencies() { :; }
apply_hlpilot_boot_logo() { :; }
show_agnos_update_failure() { :; }
sleep() { :; }
python3() {
  case "$*" in
    *"c3_agnos20.py boot") say boot; return "$CODE" ;;
    *--verify*) say "$(basename "${@: -1}")"; exit 0 ;;
  esac
}
exec() { case "$*" in *"c3_agnos20.py watch"*) say watch ;; esac; }
""" + env_source + source + "\nagnos_init\nwait\n"
  parts = harness.split(f"< {tmp_path}/VERSION")
  assert len(parts) - 1 == VERSION_READS
  if fails is not None:
    harness = f"< {tmp_path}/VERSION".join(parts[:fails + 1]) + f"< {tmp_path}/unreadable" + f"< {tmp_path}/VERSION".join(parts[fails + 1:])
  subprocess.run([bash, "-c", harness], cwd=tmp_path, env={**os.environ, "CODE": str(code), "AGNOS_VERSION": passed_on}, timeout=20, check=False)
  return (tmp_path / "calls").read_text().splitlines()


def test_script_runs_without_openpilot(tmp_path):
  # The launcher calls it before any package is installed.
  result = subprocess.run([sys.executable, "-I", "-S", str(SCRIPT)], cwd=tmp_path, capture_output=True, text=True, timeout=20)
  assert result.returncode == 2 and "scripts/c3_agnos20.py on" in result.stdout, result.stderr


@pytest.mark.parametrize(("model", "content", "flashes"), [
  ("tici", None, True), ("tici", '{"phase": "confirmed"}', True), ("tici", '{"phase": "testing", "boots": 1}', False),
  ("tici", '{"phase": "returning"}', False), ("tici", "", False), ("mici", '{"phase": "testing"}', True),
])
def test_updater_leaves_the_19_8_slot_alone_until_20_8_is_confirmed(tmp_path, monkeypatch, model, content, flashes):
  # updated.py needs the compiled Params library, so only this function is run.
  source = (Path(BASEDIR) / "openpilot/system/updated/updated.py").read_text(encoding="utf-8")
  source = source.replace("/data/hlpilot", str(tmp_path)).replace("/sys/firmware/devicetree/base/model", str(tmp_path / "model"))
  function = next(f for f in ast.parse(source).body if isinstance(f, ast.FunctionDef) and f.name == "handle_agnos_update")
  flash = Mock()
  fake = SimpleNamespace(flash_agnos_update=flash, get_target_slot_number=lambda: 0)
  monkeypatch.setitem(sys.modules, "openpilot.system.hardware.tici.agnos", fake)
  scope = {"os": os, "HARDWARE": SimpleNamespace(get_os_version=lambda: NEW), "run": lambda *a: OLD, "OVERLAY_MERGED": BASEDIR,
           "cloudlog": Mock(), "set_consistent_flag": Mock(), "set_offroad_alert": Mock()}
  exec(compile(ast.Module(body=[function], type_ignores=[]), __file__, "exec"), scope)
  (tmp_path / "model").write_text(f"comma {model}\0")
  if content is not None:
    (tmp_path / "agnos20-c3").write_text(content)
  if flashes:
    scope["handle_agnos_update"]()
    assert flash.call_args.args[0].endswith("/agnos-tici.json" if model == "tici" else "/agnos.json")
  else:
    with pytest.raises(RuntimeError, match="still being tried"):
      scope["handle_agnos_update"]()
    flash.assert_not_called()
    assert scope["set_offroad_alert"].call_args.args == ("Offroad_NeosUpdate", False)
