import subprocess
from types import SimpleNamespace

import pytest

from openpilot.system.hardware.tici import ram_logs as R


class FakeRun:
  """sudo commands succeed unless listed in fail; `systemctl show` reports rsyslog's ActiveState as state."""
  def __init__(self, fail=(), state="inactive"):
    self.calls, self.fail, self.state = [], fail, state

  def __call__(self, cmd, **kwargs):
    assert cmd[:2] == ["sudo", "-n"] and kwargs["timeout"] == R.TIMEOUT_S
    self.calls.append((cmd[2:], kwargs.get("input")))
    name = self.name(cmd[2:])
    if name == "systemctl show":
      assert cmd[2:] == ["systemctl", "show", "-p", "ActiveState", "--value", "rsyslog.service"]
      return SimpleNamespace(returncode=0, stdout=self.state + "\n")
    return SimpleNamespace(returncode=1 if name in self.fail else 0, stdout="")

  @staticmethod
  def name(cmd):
    return " ".join(cmd[:2]) if cmd[0] == "systemctl" else cmd[0]

  def names(self):
    return [self.name(c[0]) for c in self.calls]


def paths(tmp_path):
  return {"dropin": tmp_path / "d" / "50.conf", "applied": tmp_path / "applied"}


def test_first_call_limits_the_journal_and_stops_rsyslog(tmp_path):
  run = FakeRun()
  assert R.limit_ram_logs(run, var_log="/var/log", **paths(tmp_path)) == ["journal", "rsyslog", "var_log"]
  assert run.names() == ["mkdir", "tee", "systemctl restart", "tee", "journalctl", "systemctl mask", "systemctl stop",
                         "systemctl show", "find"]
  assert run.calls[1] == (["tee", str(tmp_path / "d" / "50.conf")], R.JOURNAL_CONF)
  assert run.calls[3] == (["tee", str(tmp_path / "applied")], R.JOURNAL_CONF)
  assert "RuntimeMaxUse=16M" in R.JOURNAL_CONF and "ForwardToSyslog=no" in R.JOURNAL_CONF
  assert run.calls[5][0] == ["systemctl", "mask", "--runtime", "rsyslog.service", "syslog.socket"]
  find = run.calls[8][0]
  assert find[:6] == ["find", "/var/log", "-maxdepth", "1", "-type", "f"] and find[-1] == "-delete"
  assert "syslog.[0-9]*" in find and "kern.log" in find and find[-2] == ")" and find[-3] != "-o"   # no dangling -o


def test_journal_is_not_restarted_again_once_applied(tmp_path):
  p = paths(tmp_path)
  p["dropin"].parent.mkdir()
  p["dropin"].write_text(R.JOURNAL_CONF)
  p["applied"].write_text(R.JOURNAL_CONF)
  run = FakeRun()
  R.limit_ram_logs(run, **p)
  assert "systemctl restart" not in run.names() and "tee" not in run.names()


def test_a_failed_restart_is_tried_again_on_the_next_call(tmp_path):
  p = paths(tmp_path)
  run = FakeRun(fail=("systemctl restart",))
  assert "journal" not in R.limit_ram_logs(run, **p)
  p["dropin"].parent.mkdir()
  p["dropin"].write_text(R.JOURNAL_CONF)          # the setting was written, journald did not take it
  run = FakeRun()
  assert "journal" in R.limit_ram_logs(run, **p)
  assert "systemctl restart" in run.names()


@pytest.mark.parametrize("state", ["active", "deactivating", "reloading", "activating"])
def test_files_stay_while_rsyslog_still_runs_or_is_still_stopping(tmp_path, state):
  run = FakeRun(fail=("systemctl stop",), state=state)
  assert "rsyslog" not in R.limit_ram_logs(run, **paths(tmp_path))
  assert "find" not in run.names()


def test_a_failed_journald_restart_or_rsyslog_stop_is_retried_in_the_background(tmp_path):
  applied = tmp_path / "applied"

  def call(changed, restarted):
    def limit():
      if restarted:
        applied.write_text(R.JOURNAL_CONF)
      return changed
    return limit
  # journald restart failed; rsyslog still deactivating; the files failed to delete; then all done
  steps = [call(["rsyslog", "var_log"], False), call(["journal"], True), call(["rsyslog"], True),
           call(["rsyslog", "var_log"], True), call(["rsyslog", "var_log"], True)]
  sleeps = []
  assert R.limit_ram_logs_until_done(lambda: steps.pop(0)(), applied, attempts=5, retry_s=60, sleep=sleeps.append)
  assert len(steps) == 1 and sleeps == [60, 60, 60]
  calls = []
  assert not R.limit_ram_logs_until_done(lambda: calls.append(1) or [], tmp_path / "none", attempts=3, sleep=lambda _: None)
  assert len(calls) == 3


def test_errors_and_timeouts_are_swallowed(tmp_path):
  def run(cmd, **kwargs):
    raise subprocess.TimeoutExpired(cmd, 1)
  assert R.limit_ram_logs(run, **paths(tmp_path)) == []   # is-active failing to run is not proof rsyslog stopped


def test_the_find_expression_matches_only_rsyslog_files(tmp_path):
  logs = tmp_path / "log"
  logs.mkdir()
  for name in ("syslog", "syslog.1", "kern.log.2.gz", "auth.log", "syslog.manual-backup", "wtmp", "btmp", "lastlog"):
    (logs / name).write_text("x")
  (logs / "apt").mkdir()

  def run(cmd, **kwargs):
    if cmd[2] == "find":
      return subprocess.run(cmd[2:], capture_output=True)
    return SimpleNamespace(returncode=0, stdout="inactive\n" if cmd[2:4] == ["systemctl", "show"] else "")
  R.limit_ram_logs(run, var_log=str(logs), **paths(tmp_path))
  assert sorted(p.name for p in logs.iterdir()) == ["apt", "btmp", "lastlog", "syslog.manual-backup", "wtmp"]
