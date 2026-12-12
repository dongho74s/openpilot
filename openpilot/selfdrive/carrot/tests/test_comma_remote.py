from types import SimpleNamespace

from openpilot.selfdrive.carrot import comma_remote as C


def fake(codes):
  calls = []
  def run(cmd, **kwargs):
    calls.append(cmd)
    return SimpleNamespace(returncode=codes.get(cmd[0], 0), stdout="", stderr="boom")
  return run, calls


def test_not_installed_spawns_nothing():
  run, calls = fake({})
  assert C.step(run, installed=lambda: False) is False
  assert calls == []


def test_running_service_is_only_looked_at():
  run, calls = fake({"systemctl": 0})
  assert C.step(run, installed=lambda: True) is False
  assert [c[0] for c in calls] == ["systemctl"]


def test_stopped_service_is_started_with_sudo():
  run, calls = fake({"systemctl": 3, "sudo": 0})
  assert C.step(run, installed=lambda: True) is True
  assert calls[1][:2] == ["sudo", "-n"] and calls[1][-1] == "start"


def test_failed_start_is_reported(capsys):
  run, calls = fake({"systemctl": 3, "sudo": 1})
  assert C.step(run, installed=lambda: True) is True
  assert "unavailable" in capsys.readouterr().out
