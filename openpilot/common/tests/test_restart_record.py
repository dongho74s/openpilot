import json
import threading
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.common import restart_record as rr

SMPL = "[    1.22] qcom,qpnp-power-on c440000.qcom,spmi:qcom,pm8998@0:qcom,power-on@800: PMIC@SID0 Power-on reason: Triggered from SMPL " + \
       "(sudden momentary power loss) and 'cold' boot\n... PMIC@SID0: Unknown power-off reason\n... PMIC@SID2 Power-on reason: Triggered from PON1"
UVLO = "\n... PMIC@SID0: Power-off reason: Triggered from UVLO (Under Voltage Lock Out)"
CABLE = "PMIC@SID0 Power-on reason: Triggered from CBL (external power supply) and 'cold' boot\n" + \
        "PMIC@SID0: Power-off reason: Triggered from PS_HOLD (PS_HOLD/MSM controlled shutdown)\n" + \
        "PMIC@SID2: Power-off reason: Triggered from GP1 (Keypad_Reset1)"
RESTARTED = "...\n[  303.1] reboot: Restarting system\n"
PANIC = "Kernel panic - not syncing: Fatal exception"


class Params(dict):
  def put(self, key, value):
    self[key] = json.loads(json.dumps(value))


class Off(Exception):
  """The comma goes off while a thread sleeps."""


@pytest.fixture
def comma(tmp_path, monkeypatch):
  """A comma whose boots, kernel log and last console a test sets. Its background work is done at once."""
  state = NS(params=Params(), logged=[], now=0., journal=CABLE, survives=False)
  (tmp_path / "pstore").mkdir()

  def sleep(_):
    if not state.survives:
      raise Off

  def in_background(work, *args):
    if getattr(work, "__name__", "") != "_save":
      try:
        work(*args)
      except Exception:
        pass
    return NS(is_alive=lambda: False)
  monkeypatch.setattr(rr, "FOLDER", tmp_path / "hl-restart")
  monkeypatch.setattr(rr, "BOOT_ID", tmp_path / "boot_id")
  monkeypatch.setattr(rr, "PSTORE", tmp_path / "pstore")
  monkeypatch.setattr(rr, "on_device", lambda: True)
  monkeypatch.setattr(rr, "time", NS(monotonic=lambda: state.now, sleep=sleep, strftime=time.strftime))
  monkeypatch.setattr(rr, "subprocess", NS(run=lambda *_, **__: NS(stdout=state.journal)))
  monkeypatch.setattr(rr, "_in_background", in_background)

  def manager():
    rr.begin_session(state.params, state.commit)
    rr.add_power_chip(state.params, state.logged.append)
    return state.params.get(rr.PARAM)

  def boot(name, commit="a" * 40, journal=CABLE, console=None, manager_starts=True):
    state.now, state.journal, state.commit = 12., journal, commit
    (tmp_path / "boot_id").write_text(name + "\n")
    (tmp_path / "pstore/console-ramoops-0").unlink(missing_ok=True)
    if console:
      (tmp_path / "pstore/console-ramoops-0").write_text(console)
    return manager() if manager_starts else None

  def feed(recorder, voltage, ignition=True, onroad=True):
    """One sample, half a second later. Whether it was saved."""
    state.now += .5
    recorder.update(voltage, ignition, onroad)
    saved = recorder.wake.is_set()
    if saved:
      recorder.wake.clear()
      recorder._save_newest()
    return saved

  def drive(until, voltage=12600, ignition=True, onroad=True, recorder=None):
    recorder = recorder or rr.SessionRecorder(clock=lambda: state.now)
    while state.now < until:
      feed(recorder, voltage, ignition, onroad)
    return recorder
  state.boot, state.manager, state.feed, state.drive = boot, manager, feed, drive
  return state


def test_first_boot_has_no_record(comma):
  assert comma.boot("one")["cause"] == "no_record"


def test_first_boot_after_the_update_knows_the_param(comma):
  comma.params["LastManagerExitReason"] = "DoReboot 2026-12-26 18:00:01.5"
  assert comma.boot("one", console=RESTARTED) | {"powerOn": "", "powerOff": ""} == {
    "cause": "reboot", "exit": "DoReboot", "kernel": "Restarting system", "powerOn": "", "powerOff": ""}


def test_commanded_restart_says_who_and_the_voltage(comma):
  comma.boot("one")
  comma.drive(300)
  rr.request("web_reset_calibration")
  rr.note_exit("DoReboot", (12340, rr.time.monotonic()))
  comma.now += 3
  rr.note_exit("system_stop", keep=True)
  record = comma.boot("two", console=RESTARTED)
  assert {k: record[k] for k in ("cause", "by", "exit", "kernel", "ignition", "onroad", "volts", "lowVolts", "voltsAge", "uptime", "updated")} == {
    "cause": "reboot", "by": "web_reset_calibration", "exit": "DoReboot", "kernel": "Restarting system", "ignition": True, "onroad": True,
    "volts": 12.34, "lowVolts": 12.34, "voltsAge": 0., "uptime": 300, "updated": False}
  assert "PS_HOLD" in record["powerOff"] and comma.logged[-1] == {"event": "last restart", **record}
  assert sorted(p.name for p in rr.FOLDER.iterdir()) == ["boot.json"]


def test_update_shows_in_the_commit(comma):
  comma.boot("one")
  rr.request("auto_update")
  rr.note_exit("DoReboot")
  record = comma.boot("two", commit="b" * 40)
  assert (record["cause"], record["by"], record["updated"], record["commit"]) == ("reboot", "auto_update", True, "a" * 9)


@pytest.mark.parametrize("journal,cause", [(SMPL, "power_loss"), (CABLE, "unexpected"), ("", "unexpected"),
                                           (SMPL.replace("'cold'", "'warm'"), "unexpected"), (SMPL.replace("'cold'", "'warm'") + UVLO, "unexpected"),
                                           (SMPL + UVLO, "power_loss"), (UVLO, "power_loss")])
def test_sudden_cut_keeps_the_last_voltage(comma, journal, cause):
  comma.boot("one")
  assert comma.feed(comma.drive(300), 9430)  # the last sample before it went dark
  record = comma.boot("two", journal=journal)
  assert (record["cause"], record["volts"], record["lowVolts"], record["voltsAge"]) == (cause, 9.43, 9.43, 0.)
  assert "by" not in record and "exit" not in record and record["onroad"]


@pytest.mark.parametrize("by,reason,journal,console,agnos,cause", [
  (None, None, CABLE, RESTARTED, {}, "system_stop"),
  (None, None, CABLE, PANIC, {}, "kernel_panic"),
  (None, None, CABLE, "nothing special", {"LastPowerDropDetected": "2026-12-26 18:00"}, "power_loss"),
  (None, "system_stop", CABLE, None, {"LastPowerDropDetected": "2026-12-26 18:00"}, "power_loss"),
  (None, None, CABLE, None, {"LastAgnosPowerMonitorShutdown": "2026-12-26 18:00"}, "system_stop"),
  (None, "system_stop", CABLE, RESTARTED, {}, "system_stop"),
  (None, "AutomaticShutdown low_voltage", CABLE, None, {}, "low_voltage"),
  (None, "AutomaticShutdown offroad_timeout", CABLE, None, {}, "offroad_timeout"),
  (None, "DoShutdown", CABLE, None, {}, "poweroff"),
  (None, "DoUninstall", CABLE, RESTARTED, {}, "reboot"),
  # Not through the manager, or it had no time to say so
  ("web_reboot", "system_stop", CABLE, RESTARTED, {}, "reboot"),
  ("web_reboot", None, CABLE, RESTARTED, {}, "reboot"),
  ("web_poweroff", None, CABLE, "reboot: Power down", {}, "poweroff"),
  # Asked, but this is what happened
  ("web_reboot", None, SMPL, None, {}, "power_loss"),
  ("web_reboot", None, CABLE, None, {}, "unexpected"),
  ("web_reboot", None, CABLE, PANIC + "\n[ 9.1] reboot: Restarting system", {}, "kernel_panic"),
  # exit.json was not finished before the system stopped it
  (None, "system_stop", CABLE, None, {"LastManagerExitReason": "AutomaticShutdown low_voltage 2026-12-26 18:00:01.5"}, "low_voltage"),
  (None, None, CABLE, None, {"LastManagerExitReason": "DoReboot 2026-12-26 18:00:01.5"}, "reboot"),
  ("web_poweroff", None, CABLE, PANIC, {}, "kernel_panic"),
])
def test_causes(comma, by, reason, journal, console, agnos, cause):
  comma.boot("one")
  if by:
    rr.request(by)
  if reason:
    rr.note_exit(reason)
  comma.params.update(agnos)
  assert comma.boot("two", journal=journal, console=console)["cause"] == cause


def test_a_request_that_did_not_restart_it_is_not_the_reason(comma):
  # What asked is still running a minute later and takes it back
  comma.boot("one")
  comma.drive(20, ignition=False)
  comma.survives = True
  rr.request("web_reboot")
  assert not (rr.FOLDER / "request.json").exists()
  # It was restarted itself: what the others saved later tells
  comma.survives = False
  rr.request("web_reboot")
  comma.now += 70
  rr.note_exit("system_stop")
  record = comma.boot("two")
  assert record["cause"] == "system_stop" and "by" not in record


def test_a_second_request_stays_when_the_first_is_taken_back(comma, monkeypatch):
  comma.boot("one")
  comma.survives = True
  monkeypatch.setattr(rr.time, "sleep", lambda _: rr._write("request.json", {"boot": "one", "uptime": 70., "by": "screen_reboot"}))
  rr.request("web_reboot")
  assert rr._read("request.json")["by"] == "screen_reboot"


def test_an_older_request_does_not_replace_a_newer_one(comma):
  comma.boot("one")
  rr._write("request.json", {"boot": "one", "uptime": 13., "by": "web_poweroff"})
  rr.request("web_reboot")   # at 12, on a slow disk
  assert rr._read("request.json")["by"] == "web_poweroff"


def test_a_request_from_before_the_manager_started_is_for_the_next_record(comma):
  comma.boot("one")
  comma.drive(300, voltage=9360)
  comma.boot("two", manager_starts=False)
  rr.request("web_reboot")
  record = comma.manager()
  assert "by" not in record and record["volts"] == 9.36
  rr.note_exit("system_stop")
  record = comma.boot("three")
  assert (record["cause"], record["by"]) == ("reboot", "web_reboot")


def test_a_boot_that_could_not_write_its_name(comma, monkeypatch):
  comma.boot("one")
  write = rr._write
  with monkeypatch.context() as m:
    m.setattr(rr, "_write", lambda name, value: name != "boot.json" and write(name, value))
    second = comma.boot("two")
  comma.drive(100, voltage=10700, ignition=False)
  assert comma.manager() == second
  comma.drive(200, voltage=10700, ignition=False)
  rr.note_exit("AutomaticShutdown low_voltage", (10690, comma.now))
  record = comma.boot("three")
  assert (record["cause"], record["volts"]) == ("low_voltage", 10.69)


def test_no_thread_for_the_kernel_log(comma, monkeypatch):
  comma.boot("one")
  rr.note_exit("AutomaticShutdown low_voltage", (10800, 12.))
  comma.boot("two")
  comma.feed(comma.drive(100), 9500)
  background = rr._in_background
  monkeypatch.setattr(rr, "_in_background", lambda work, *args: background(work, *args) if args else None)
  record = comma.boot("three")
  assert (record["cause"], record["volts"]) == ("unexpected", 9.5)


def test_parts_of_an_older_boot_are_left_out(comma):
  comma.boot("one")
  comma.drive(300)
  rr.request("web_reboot")
  rr.note_exit("DoReboot", (12000, rr.time.monotonic()))
  comma.boot("two")
  # Off again before anything but the manager's start
  record = comma.boot("three", journal=SMPL)
  assert record == {"cause": "power_loss", "uptime": 12, "commit": "a" * 9, "updated": False,
                    "powerOn": "SMPL (sudden momentary power loss) and 'cold' boot"}


def test_a_boot_whose_manager_never_started(comma):
  comma.boot("one")
  comma.drive(300, voltage=9450)
  comma.boot("two", manager_starts=False)
  rr.request("recovery_update")
  record = comma.boot("three", commit="b" * 40, console=RESTARTED)
  assert (record["cause"], record["by"], record["updated"]) == ("reboot", "recovery_update", True) and "volts" not in record


def test_manager_restart_keeps_the_record_and_did_not_end_the_boot(comma):
  comma.boot("one")
  rr.request("web_reboot")
  rr.note_exit("DoReboot")
  first = comma.boot("two")
  comma.drive(41)
  rr.note_exit("system_stop")
  assert comma.manager() == first
  comma.feed(comma.drive(46), 9500)
  record = comma.boot("three", journal=SMPL)
  assert (record["cause"], record["volts"]) == ("power_loss", 9.5) and "exit" not in record
  # The new manager says itself why it stops, whatever the one before it said
  rr.note_exit("system_stop")
  comma.manager()
  rr.note_exit("system_stop", keep=True)
  assert rr._read("exit.json")["reason"] == "system_stop"


def test_saves_are_rare_except_when_something_happens(comma):
  comma.boot("one")
  recorder = rr.SessionRecorder(clock=lambda: comma.now)
  assert 59 <= sum(comma.feed(recorder, 12600) for _ in range(1200)) <= 61                         # 10 minutes of driving
  assert 9 <= sum(comma.feed(recorder, 12600, False, False) for _ in range(1200)) <= 12            # and parked
  assert [comma.feed(recorder, v, True, False) for v in (12600, 12100, 11500, 11000, 9400, 9300)] == [True, False, True, False, True, False]
  assert rr._read("alive.json")["low"] == 9400


def test_a_second_drop_is_saved_too(comma):
  comma.boot("one")
  recorder = comma.drive(30)
  assert [comma.feed(recorder, v) for v in (10500, 12500, 9800)] == [True, False, True]
  record = comma.boot("two")
  assert (record["volts"], record["lowVolts"]) == (9.8, 9.8)


def test_flapping_ignition_and_voltage_cannot_wear_the_disk(comma):
  comma.boot("one")
  recorder = comma.drive(100)
  saves = sum(comma.feed(recorder, 12600 if i % 2 else 10000, bool(i % 4 < 2), False) for i in range(1200))
  assert saves <= 10 * (2 * rr.EXTRA_SAVES + 6) + 2 * rr.EXTRA_SAVES


def test_a_gap_in_the_voltage(comma):
  comma.boot("one")
  recorder = comma.drive(15.5, voltage=13500)
  for _ in range(60):
    comma.feed(recorder, None)
  record = comma.boot("two")
  assert record["volts"] == 13.5 and 20 <= record["voltsAge"] <= 30   # the last one, with its age
  # Back again: never older than the interval
  for ignition, every in ((True, rr.SAVE_S), (False, rr.SAVE_PARKED_S)):
    recorder = comma.drive(15.5, voltage=13500, ignition=ignition)
    comma.now = 15.5
    for i in range(400):
      comma.feed(recorder, None if 9 <= i < 11 else 12700, ignition)
      if i > 20:
        assert comma.now - rr._read("alive.json")["voltageAt"] <= every
    comma.boot("two" if ignition else "three")


def test_the_newest_voltage_wins(comma):
  comma.boot("one")
  recorder = comma.drive(20)
  assert comma.feed(recorder, 9430)
  comma.now += .2
  rr.note_exit("DoReboot", (12450, 20.))   # noted later, received before the drop
  record = comma.boot("two")
  assert (record["volts"], record["voltsAge"], record["lowVolts"], record["cause"]) == (9.43, .2, 9.43, "reboot")


def test_the_first_voltage_is_saved_at_once(comma):
  comma.boot("one")
  recorder = rr.SessionRecorder(clock=lambda: comma.now)
  assert [comma.feed(recorder, v, False, False) for v in (None, None, 12340, 12340)] == [True, False, True, False]
  # hardwared again, without a voltage yet, and then a drop
  recorder = rr.SessionRecorder(clock=lambda: comma.now)
  assert comma.feed(recorder, None, False, False) and rr._read("alive.json")["voltage"] == 12340
  assert comma.feed(recorder, 9200, False, False)
  assert comma.boot("two")["volts"] == 9.2


def test_ignition_changes_do_not_use_up_the_drops(comma):
  comma.boot("one")
  recorder = comma.drive(20)
  for i in range(80):
    comma.feed(recorder, 12600, i // 4 % 2, False)
  assert len(recorder.changes) == rr.EXTRA_SAVES and comma.feed(recorder, 9250, False, False)


def test_a_failed_save_is_tried_again(comma, monkeypatch):
  comma.boot("one")
  recorder = comma.drive(30, voltage=12500, ignition=False)
  write = rr._write
  monkeypatch.setattr(rr, "_write", lambda *_: 1 / 0)
  assert comma.feed(recorder, 9800, False)
  monkeypatch.setattr(rr, "_write", write)
  assert [comma.feed(recorder, 9800, False) for _ in range(12)] == [False] * 9 + [True] + [False] * 2   # 5 s later
  assert rr._read("alive.json")["voltage"] == 9800


@pytest.mark.parametrize("name", ["exit.json", "alive.json", "request.json", "boot.json"])
@pytest.mark.parametrize("content", ['{"boot": "two"}', "half a fi", "[]",
                                     '{"boot": "two", "uptime": 5, "voltage": "x", "voltageAt": null, "by": 3, "reason": 4}'])
def test_a_damaged_file_never_keeps_the_record_before_it(comma, name, content):
  comma.boot("one")
  rr.request("web_reboot")
  rr.note_exit("DoReboot", (13700, rr.time.monotonic()))
  assert comma.boot("two")["by"] == "web_reboot"
  comma.drive(20)
  (rr.FOLDER / name).write_text(content)
  record = comma.boot("three")
  assert record["cause"] in ("unexpected", "no_record") and record.get("by") != "web_reboot" and record.get("volts") != 13.7
  assert comma.boot("four", journal=SMPL)["cause"] == "power_loss"


def test_nothing_raises(comma, tmp_path, monkeypatch):
  comma.boot("one")
  recorder = rr.SessionRecorder(clock=lambda: comma.now)
  for broken in ("strftime", "monotonic"):
    with monkeypatch.context() as m:
      m.setattr(rr.time, broken, lambda *_: 1 / 0)
      recorder.update(12000, True, True)
      rr.request("web_reboot")
      rr.note_exit("DoReboot")
  recorder.update("volts", True, True)
  monkeypatch.setattr(rr, "BOOT_ID", tmp_path / "missing")
  rr.request("web_reboot")
  rr.note_exit("DoReboot")
  rr.SessionRecorder().update(12000, True, True)


def test_nothing_is_written_off_the_device(comma, monkeypatch):
  monkeypatch.setattr(rr, "on_device", lambda: False)
  rr.request("web_reboot")
  rr.note_exit("DoReboot")
  comma.drive(20)
  assert comma.boot("one") is None and not rr.FOLDER.exists()


def test_no_caller_waits_for_the_disk_or_the_kernel_log(tmp_path, monkeypatch):
  """With the real threads, on a disk that hangs."""
  hangs, entered = threading.Event(), []
  (tmp_path / "boot_id").write_text("one")
  monkeypatch.setattr(rr, "BOOT_ID", tmp_path / "boot_id")
  monkeypatch.setattr(rr, "FOLDER", tmp_path / "hl-restart")
  monkeypatch.setattr(rr, "on_device", lambda: True)
  monkeypatch.setattr(rr, "_write", lambda name, value: (entered.append(name), hangs.wait(20)))
  monkeypatch.setattr(rr, "power_chip", lambda: hangs.wait(20) and {"powerOn": "SMPL"})
  (tmp_path / "console-ramoops-0").write_text(PANIC)
  monkeypatch.setattr(rr, "PSTORE", tmp_path)
  params, start = Params(), time.perf_counter()
  rr.begin_session(params, "a" * 40)
  rr.add_power_chip(params, print)
  recorder = rr.SessionRecorder()
  for i in range(50):
    recorder.update(12000 - 200 * (i % 10), i % 2, True)
  rr.request("web_reboot")
  rr.note_exit("AutomaticShutdown low_voltage", (10800, rr.time.monotonic()))
  assert time.perf_counter() - start < 2
  assert params[rr.PARAM] == {"cause": "no_record", "kernel": "Kernel panic"} and len(recorder.pending) <= 1   # a panic is there at once
  hangs.set()
  deadline = time.perf_counter() + 5
  while params[rr.PARAM].get("powerOn") is None and time.perf_counter() < deadline:
    rr.add_power_chip(params, lambda _: None)   # late, but not lost
    time.sleep(.01)
  assert params[rr.PARAM]["powerOn"] == "SMPL"
  assert {"boot.json", "alive.json", "request.json", "exit.json"} <= set(entered)
