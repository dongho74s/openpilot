import asyncio
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.tuning_advice import runner

# loaded on its own so the test does not import every other feature (and msgq) through features/__init__.py
_spec = importlib.util.spec_from_file_location("openpilot.selfdrive.carrot.server.features.tuning_advice_test",
                                               Path(__file__).parents[1] / "features/tuning_advice.py")
F = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(F)


@pytest.fixture
def feature(monkeypatch, tmp_path):
  state, logs = tmp_path / "state", tmp_path / "realdata"
  state.mkdir()
  logs.mkdir()
  monkeypatch.setattr(F, "CARROT_STATE_DIR", str(state))
  monkeypatch.setattr(F, "REALDATA", str(logs))
  monkeypatch.setattr(F, "get_param_values", lambda names, defaults: {"LateralAccelLimit": 35})
  monkeypatch.setattr(runner, "mem_available_mb", lambda: 2000.0)   # a comma with room (no /proc/meminfo on a Mac)
  flags = {"IsOnroad": False}
  params = SimpleNamespace(get_bool=lambda key: flags.get(key, False), get=lambda key: flags.get(key, False))
  monkeypatch.setattr(F, "_params", lambda: params)
  # the manager's state file (system/manager/parked.py): the car off or parked
  monkeypatch.setattr(F, "_web_allowed", lambda offroad: offroad or flags.get("IsParked", False))
  # the manager's state written after the apply request (system/manager/parked.py state_after)
  monkeypatch.setattr(F, "_state_after", lambda t0: {"t": t0 + 0.1, "allowed": flags.get("StateAllows", True)})
  job = F.Job()
  starts = []
  monkeypatch.setattr(job, "start", lambda auto=False: starts.append(1) or True)
  monkeypatch.setattr(job, "stop", lambda: starts.append("stop"))
  monkeypatch.setattr(F, "JOB", job)
  return SimpleNamespace(state=state, logs=logs, flags=flags, params=params, starts=starts, job=job)


def route(f, name, segments=1):
  for n in range(segments):
    (f.logs / f"{name}--{n}").mkdir()


def write_result(f, newest, version=runner.VERSION):
  (f.state / runner.RESULT_NAME).write_text(json.dumps({"version": version, "newest_route": newest, "route": newest}))


def call(handler):
  response = asyncio.run(handler(None))
  return response.status, json.loads(response.body)


def test_a_new_drive_needs_an_analysis(feature):
  route(feature, "00000251--ec2aec2b03")
  route(feature, "00000252--3d51466b37", 3)
  status, p = call(F.api_status)
  assert status == 200 and p["newest_route"] == "00000252--3d51466b37"
  assert p["result"] is None and p["needs_run"] and p["can_run"] and p["current"] == {"LateralAccelLimit": 35}
  write_result(feature, "00000252--3d51466b37")
  assert not call(F.api_status)[1]["needs_run"]
  write_result(feature, "00000252--3d51466b37", version=runner.VERSION + 1)   # an older/newer format is ignored
  assert call(F.api_status)[1]["result"] is None


def test_the_button_runs_with_the_ignition_on_or_off(feature):
  feature.flags["IsOnroad"] = True
  assert call(F.api_run)[0] == 200
  feature.flags["IsOnroad"] = False
  assert call(F.api_run)[0] == 200
  assert feature.starts == [1, 1]


def test_while_driving_the_target_is_the_drive_before(feature):
  route(feature, "00000252--3d51466b37")
  route(feature, "00000253--121bd0b631")          # being recorded
  write_result(feature, "00000252--3d51466b37")
  feature.flags["IsOnroad"] = True
  p = call(F.api_status)[1]
  assert p["newest_route"] == "00000252--3d51466b37" and not p["needs_run"]
  feature.flags["IsOnroad"] = False
  p = call(F.api_status)[1]
  assert p["newest_route"] == "00000253--121bd0b631" and p["needs_run"]


def test_automatic_run_once_per_drive_after_a_parked_minute(feature):
  route(feature, "00000252--3d51466b37")
  F.tick(feature.params, 1000.0)
  F.tick(feature.params, 1000.0 + F.PARKED_BEFORE_START - 1)
  assert feature.starts == []
  F.tick(feature.params, 1000.0 + F.PARKED_BEFORE_START)
  assert feature.starts == [1]
  F.tick(feature.params, 2000.0)                 # same newest route, nothing written yet: not again
  assert feature.starts == [1]
  route(feature, "00000253--121bd0b631")         # the next drive
  F.tick(feature.params, 3000.0)
  assert feature.starts == [1, 1]


def test_the_ignition_does_not_stop_a_manual_run(feature, monkeypatch):
  monkeypatch.setattr(feature.job, "running", lambda: True)
  elapsed = [0.0]
  monkeypatch.setattr(feature.job, "elapsed", lambda: elapsed[0])
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 10.0)
  feature.flags["IsOnroad"] = False
  F.tick(feature.params, 20.0)
  assert feature.starts == []
  elapsed[0] = F.RUN_TIMEOUT + 1
  F.tick(feature.params, 30.0)                     # only a run that hangs for an hour is stopped
  assert feature.starts == ["stop"]


def test_automatic_run_never_starts_with_the_ignition_on(feature):
  route(feature, "00000252--3d51466b37")
  route(feature, "00000253--121bd0b631")          # booted with the ignition: straight onroad
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 0.0)
  F.tick(feature.params, 10000.0)
  assert feature.starts == []                     # parked-only: no automatic start while driving
  feature.flags["IsOnroad"] = False
  F.tick(feature.params, 20000.0)
  F.tick(feature.params, 20000.0 + F.PARKED_BEFORE_START)
  assert feature.starts == [1]                    # analysed once parked


def test_an_automatic_run_is_stopped_when_the_ignition_comes_on(feature, monkeypatch):
  monkeypatch.setattr(feature.job, "running", lambda: True)
  feature.job.auto_started = True
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 10.0)
  assert feature.starts == ["stop"] and not feature.job.auto_started


def test_a_runner_left_from_before_a_server_restart_still_counts(feature, monkeypatch):
  import os
  monkeypatch.setattr(runner, "is_runner", lambda pid: True)
  fd = runner.acquire_lock(str(feature.state))     # held by "another" runner
  try:
    job = F.Job()
    assert job.running() and job.other_pid() == os.getpid()
    assert job.start() is False                    # no second analysis
  finally:
    os.close(fd)
  assert not F.Job().running()


def test_a_put_off_run_is_tried_again_after_the_ignition_changes(feature):
  route(feature, "00000252--3d51466b37")
  route(feature, "00000253--121bd0b631")
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 0.0)
  F.tick(feature.params, 10000.0)
  assert feature.starts == []                     # put off while driving
  feature.flags["IsOnroad"] = False                # parked: the newest drive is 253 now
  F.tick(feature.params, 20000.0)
  F.tick(feature.params, 20000.0 + F.PARKED_BEFORE_START)
  assert feature.starts == [1]


class ApplyRequest:
  def __init__(self, body):
    self.body = body

  async def json(self):
    return self.body


def apply(body):
  response = asyncio.run(F.api_apply(ApplyRequest(body)))
  return response.status, json.loads(response.body)


@pytest.fixture
def advice(feature, monkeypatch):
  import openpilot.selfdrive.carrot.server.services.param_changes as pc
  import openpilot.selfdrive.carrot.server.services.params as sp
  import openpilot.selfdrive.carrot.server.services.settings as ss
  writes, records = [], []
  monkeypatch.setattr(sp, "set_param_value", lambda name, value, setting=None: writes.append((name, value)))
  monkeypatch.setattr(pc, "append_param_change", lambda *a, **k: records.append((a, k)))
  monkeypatch.setattr(ss, "get_settings_cached", lambda: (None, None, {}, None))
  route(feature, "00000252--3d51466b37")
  (feature.state / runner.RESULT_NAME).write_text(json.dumps({
    "version": runner.VERSION, "newest_route": "00000252--3d51466b37", "route": "00000252--3d51466b37",
    "recommendation": {"status": "change", "param": "LateralAccelLimit", "from": 35, "to": 40}}))
  return SimpleNamespace(writes=writes, records=records)


def test_apply_writes_the_recommendation_when_parked(feature, advice):
  status, p = apply({"name": "LateralAccelLimit", "value": 40})
  assert status == 200 and advice.writes == [("LateralAccelLimit", 40)]
  assert advice.records[0][0][:3] == ("LateralAccelLimit", 35, 40) and advice.records[0][1]["source"] == "tuning_advice"


def test_apply_is_refused_with_the_ignition_on(feature, advice):
  feature.flags["IsOnroad"] = True
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  feature.flags["IsOnroad"] = False
  feature.flags["IsEngaged"] = True
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []


def test_apply_only_the_current_recommendation_for_the_newest_drive(feature, advice):
  assert apply({"name": "LateralTorqueKpV", "value": 170})[0] == 409
  assert apply({"name": "LateralAccelLimit", "value": 45})[0] == 409
  route(feature, "00000253--121bd0b631")          # a newer drive, not analysed yet
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []


def test_a_holder_that_is_not_a_verified_runner_is_never_signalled(feature, monkeypatch):
  import os
  monkeypatch.setattr(runner, "is_runner", lambda pid: False)   # e.g. the file still has an old, reused pid
  sent = []
  monkeypatch.setattr(F.os, "killpg", lambda pid, sig: sent.append(pid))
  monkeypatch.setattr(F.os, "kill", lambda pid, sig: sent.append(pid))
  fd = runner.acquire_lock(str(feature.state))
  try:
    job = F.Job()
    assert job.running() and job.other_pid() is None
    job.stop()
    assert sent == []
  finally:
    os.close(fd)


def test_apply_reads_the_ignition_again_right_before_writing(feature, advice, monkeypatch):
  real = F.get_param_values

  def switch_on_meanwhile(names, defaults):
    feature.flags["IsOnroad"] = True               # the car is started while the values are being read
    return real(names, defaults)
  monkeypatch.setattr(F, "get_param_values", switch_on_meanwhile)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []


def test_apply_refuses_when_the_state_cannot_be_read(feature, advice, monkeypatch):
  def broken(key):
    raise OSError("params unavailable")
  monkeypatch.setattr(feature.params, "get", broken)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  # the native Params returns nothing (get) / False (get_bool) for a file it cannot read: not parked
  monkeypatch.setattr(feature.params, "get", lambda key: None)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []


def test_parked_runs_do_not_look_at_memory(feature, monkeypatch):
  route(feature, "00000253--121bd0b631")
  monkeypatch.setattr(runner, "mem_available_mb", lambda: 10.0)
  F.tick(feature.params, 1000.0)
  F.tick(feature.params, 1000.0 + F.PARKED_BEFORE_START)
  assert feature.starts == [1]                     # ignition off: the runner never waits or stops for memory


def test_an_automatic_run_is_stopped_after_a_server_restart(feature, monkeypatch):
  # The runner survived the restart (lock held by pid 123); this server never
  # started it, so only the persisted marker says it was automatic.
  feature.job._write_auto_marker(True, 123)
  monkeypatch.setattr(feature.job, "running", lambda: True)
  monkeypatch.setattr(feature.job, "other_pid", lambda: 123)
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 10.0)
  assert feature.starts == ["stop"]


@pytest.mark.parametrize("auto,pid", [(False, 123), (True, 999)])
def test_a_manual_or_stale_marker_never_stops_the_runner(feature, monkeypatch, auto, pid):
  # A manual run's marker, and a stale automatic marker naming a different
  # (finished) runner, both leave the running analysis alone.
  feature.job._write_auto_marker(auto, pid)
  monkeypatch.setattr(feature.job, "running", lambda: True)
  monkeypatch.setattr(feature.job, "other_pid", lambda: 123)
  monkeypatch.setattr(feature.job, "elapsed", lambda: 0.0)
  feature.flags["IsOnroad"] = True
  F.tick(feature.params, 10.0)
  assert feature.starts == []


def test_start_persists_whether_the_run_is_automatic(feature, monkeypatch):
  job = F.Job()
  monkeypatch.setattr(F.subprocess, "Popen",
                      lambda *a, **k: SimpleNamespace(pid=4242, poll=lambda: None))
  assert job.start(auto=True)
  marker = json.loads((feature.state / F.AUTO_STARTED_NAME).read_text())
  assert marker["auto_started"] is True and marker["pid"] == 4242
  restarted = F.Job()   # a new server process: no in-memory flag
  monkeypatch.setattr(restarted, "other_pid", lambda: 4242)
  assert restarted.is_auto_started()
  monkeypatch.setattr(restarted, "other_pid", lambda: 777)   # a different runner: not this marker's
  assert not restarted.is_auto_started()
  job.proc = None
  assert job.start()   # the button: the marker now says manual, before the runner exists
  marker = json.loads((feature.state / F.AUTO_STARTED_NAME).read_text())
  assert marker["auto_started"] is False and marker["pid"] == 4242


def test_the_marker_is_cleared_once_nothing_is_running(feature):
  feature.job._write_auto_marker(True, 123)
  F.tick(feature.params, 0.0)   # parked, no runner: a stale marker must not condemn a later manual run
  assert not (feature.state / F.AUTO_STARTED_NAME).exists()


def test_apply_in_p_with_the_ignition_on(feature, advice):
  route(feature, "00000253--3d51466b37")   # the drive being recorded is newer than the analysed one
  feature.flags.update(IsOnroad=True, IsParked=True)
  assert F.build_payload(feature.params)["can_apply"] is True
  status, _ = apply({"name": "LateralAccelLimit", "value": 40})
  assert status == 200 and advice.writes == [("LateralAccelLimit", 40)]


def test_apply_in_p_is_refused_while_engaged_or_out_of_p(feature, advice):
  feature.flags.update(IsOnroad=True, IsParked=True, IsEngaged=True)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  feature.flags.update(IsEngaged=False, IsParked=False)
  assert F.build_payload(feature.params)["can_apply"] is False
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []


def test_apply_waits_for_a_manager_state_newer_than_the_request(feature, advice, monkeypatch):
  # The last state still said parked, but the car left P (or the state write failed): the newer state decides.
  route(feature, "00000253--3d51466b37")
  feature.flags.update(IsOnroad=True, IsParked=True, StateAllows=False)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  # no state written after the request within the wait: refused too
  monkeypatch.setattr(F, "_state_after", lambda t0: None)
  feature.flags.update(StateAllows=True)
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 409
  assert advice.writes == []
  # no state file at all (no manager): the explicit flags decide, as before
  monkeypatch.setattr(F, "_state_after", lambda t0: {"missing": True})
  assert apply({"name": "LateralAccelLimit", "value": 40})[0] == 200
