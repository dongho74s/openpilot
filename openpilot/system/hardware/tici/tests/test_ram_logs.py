import subprocess
from types import SimpleNamespace

from openpilot.system.hardware.tici import ram_logs as R


class FakeRun:
  def __init__(self, fail=()):
    self.calls, self.fail = [], fail

  def __call__(self, cmd, **kwargs):
    assert cmd[:2] == ["sudo", "-n"] and kwargs["timeout"] == R.TIMEOUT_S
    self.calls.append((cmd[2:], kwargs.get("input")))
    return SimpleNamespace(returncode=1 if cmd[2] in self.fail else 0)

  def names(self):
    return [c[0][0] if c[0][0] != "systemctl" else " ".join(c[0][:2]) for c in self.calls]


def test_first_call_limits_the_journal_and_stops_rsyslog(tmp_path):
  run = FakeRun()
  assert R.limit_ram_logs(run, tmp_path / "d" / "50.conf", "/var/log") == ["journal", "rsyslog", "var_log"]
  assert run.names() == ["mkdir", "tee", "systemctl restart", "journalctl", "systemctl mask", "systemctl stop", "find"]
  assert run.calls[1] == (["tee", str(tmp_path / "d" / "50.conf")], R.JOURNAL_CONF)
  assert "RuntimeMaxUse=16M" in R.JOURNAL_CONF and "ForwardToSyslog=no" in R.JOURNAL_CONF
  assert run.calls[4][0] == ["systemctl", "mask", "--runtime", "rsyslog.service", "syslog.socket"]
  find = run.calls[6][0]
  assert find[:6] == ["find", "/var/log", "-maxdepth", "1", "-type", "f"] and find[-1] == "-delete"
  assert "syslog.*" in find and "kern.log" in find and find[-2] == ")" and find[-3] != "-o"   # no dangling -o


def test_journal_is_not_restarted_again_once_set(tmp_path):
  dropin = tmp_path / "50.conf"
  dropin.write_text(R.JOURNAL_CONF)
  run = FakeRun()
  R.limit_ram_logs(run, dropin)
  assert "systemctl restart" not in run.names() and "tee" not in run.names()


def test_a_failing_step_does_not_stop_the_others(tmp_path):
  run = FakeRun(fail=("tee",))
  assert R.limit_ram_logs(run, tmp_path / "50.conf") == ["rsyslog", "var_log"]
  assert "systemctl restart" not in run.names()        # no restart without the setting


def test_errors_and_timeouts_are_swallowed(tmp_path):
  def run(cmd, **kwargs):
    raise subprocess.TimeoutExpired(cmd, 1)
  assert R.limit_ram_logs(run, tmp_path / "50.conf") == []


def test_the_find_expression_matches_only_rsyslog_files(tmp_path):
  for name in ("syslog", "syslog.1", "kern.log.2.gz", "auth.log", "wtmp", "btmp", "lastlog", "apt"):
    (tmp_path / name).write_text("x")
  (tmp_path / "apt").unlink()
  (tmp_path / "apt").mkdir()

  def run(cmd, **kwargs):
    if cmd[2] == "find":
      return subprocess.run(cmd[2:], capture_output=True)
    return SimpleNamespace(returncode=0)
  R.limit_ram_logs(run, tmp_path / "d.conf", str(tmp_path))
  assert sorted(p.name for p in tmp_path.iterdir()) == ["apt", "btmp", "lastlog", "wtmp"]
