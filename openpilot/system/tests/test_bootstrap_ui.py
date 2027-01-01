from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]


def test_build_spinner_uses_only_bootstrap_fonts():
  spinner = (REPO_ROOT / "openpilot/system/ui/spinner.py").read_text(encoding="utf-8")
  assert 'gui_app.init_window("Spinner", font_weights=(FontWeight.NORMAL, FontWeight.PRETENDARD))' in spinner
  assert "FontWeight.DISPLAY" not in spinner[spinner.index("def main():"):]
  assert "FontWeight.UNIFONT" not in spinner[spinner.index("def main():"):]


def test_build_spinner_scene_layers_are_shipped():
  # A missing layer would leave the screen blank for the whole build.
  scene = (REPO_ROOT / "openpilot/system/ui/boot_scene.py").read_text(encoding="utf-8")
  assets = REPO_ROOT / "openpilot/selfdrive/assets/boot_scene"
  for name in ("rear_body", "rear_rim", "rear_lamp", "beam", "front_body", "front_rim", "front_drl", "front_lamp"):
    assert (assets / f"{name}.png").read_bytes().startswith(b"\x89PNG")
  assert {p.stem.split("_")[0] for p in assets.glob("*.png")} == {"rear", "front", "beam"}
  for prefix in ("rear_", "front_", '"beam"'):
    assert prefix in scene


def test_continue_script_is_durable_before_installer_waits():
  installer = (REPO_ROOT / "openpilot/selfdrive/ui/installer/installer.cc").read_text(encoding="utf-8")
  write_start = installer.index("// write continue.sh")
  wait_start = installer.index("// wait for the installed software's UI")
  write = installer[write_start:wait_start]

  expected_order = (
    "fwrite(",
    "fflush(",
    "fchmod(",
    "fsync(fileno(of))",
    "fclose(",
    "rename(CONTINUE_NEW_PATH, CONTINUE_PATH)",
    'open("/data", O_RDONLY | O_DIRECTORY)',
    "fsync(data_dir_fd)",
  )
  positions = [write.index(token) for token in expected_order]
  assert positions == sorted(positions)
  assert 'run("mv /data/continue.sh.new' not in write
