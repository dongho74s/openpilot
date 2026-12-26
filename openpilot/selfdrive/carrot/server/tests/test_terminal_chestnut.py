import sys
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.server.terminal_commands.custom_commands import chestnut

BUNDLED = "custom 8516b768-CLEAN"
OLD = "custom ed4e39b7-CLEAN"


@pytest.fixture
def board(monkeypatch, tmp_path):
  state = SimpleNamespace(product=OLD, offroad=True, script="pass", commands=[])
  flash = chestnut._flash()
  monkeypatch.setattr(flash, "find_chestnut", lambda: ("dev", ("3801", "0001"), state.product) if state.product else (None, None, None))
  monkeypatch.setattr(chestnut, "_flash", lambda: flash)
  params = SimpleNamespace(get_bool=lambda key: state.offroad == (key == "IsOffroad"))
  monkeypatch.setitem(sys.modules, "openpilot.common.params", SimpleNamespace(Params=lambda: params))
  monkeypatch.setattr(chestnut, "LOG_PATH", tmp_path / "log")
  popen = chestnut.subprocess.Popen

  def start(command, **kwargs):
    state.commands.append((command, kwargs))
    return popen([sys.executable, "-c", state.script], **kwargs)
  monkeypatch.setattr(chestnut, "subprocess", SimpleNamespace(Popen=start, DEVNULL=-3, STDOUT=-2))
  return state


def test_status_never_flashes(board, capsys):
  assert chestnut.run([]) == 0
  out = capsys.readouterr().out
  assert OLD in out and BUNDLED in out and not board.commands


@pytest.mark.parametrize("change", [{"product": None}, {"offroad": False}, {"product": BUNDLED}])
def test_update_does_not_flash(board, change):
  board.__dict__.update(change)
  assert chestnut.run(["update"]) == (0 if change.get("product") == BUNDLED else 1)
  assert not board.commands


def test_update_runs_the_flasher_detached_and_shows_its_log(board, capsys):
  board.script = "print('verified')"
  assert chestnut.run(["update"]) == 0
  command, kwargs = board.commands[0]
  assert command[-1].endswith("system/hardware/chestnut/flash.py") and "flock" in command
  assert kwargs["start_new_session"]
  assert "verified" in capsys.readouterr().out


@pytest.mark.parametrize("code", [1, chestnut.LOCK_BUSY])
def test_update_reports_failure(board, code):
  board.script = f"raise SystemExit({code})"
  assert chestnut.run(["update"]) == 1
