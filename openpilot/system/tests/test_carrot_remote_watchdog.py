import hashlib
import os
import signal
import subprocess
import time
from pathlib import Path

from openpilot.common.basedir import BASEDIR

FAKE_CLOUDFLARED = """#!/usr/bin/env bash
echo "$$ args=$* token=${TUNNEL_TOKEN:-}" >> "$FAKE_LOG"
if [ -p /dev/stdout ]; then echo "$$ stdout=pipe" >> "$FAKE_LOG"; else echo "$$ stdout=file" >> "$FAKE_LOG"; fi
if [ -n "${FAKE_SPAM:-}" ]; then head -c 3000000 /dev/zero | tr '\\0' 'x' | fold -w 200; fi
trap 'echo "$$ stopped" >> "$FAKE_LOG"; exit 0' TERM
while true; do sleep 0.1; done
"""


def wait_for(pred, timeout=8.0):
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    if pred():
      return True
    time.sleep(0.05)
  return False


def lines(path: Path):
  return path.read_text().splitlines() if path.exists() else []


def test_connector_follows_enabled_flag_and_token(tmp_path):
  remote = tmp_path / "remote"
  remote.mkdir()
  fake = remote / "cloudflared"
  fake.write_text(FAKE_CLOUDFLARED)
  fake.chmod(0o755)
  fake_log = tmp_path / "fake.log"
  (remote / "config.yml").write_text("ingress: []\n")
  (remote / "cloudflared.sha256").write_text(hashlib.sha256(FAKE_CLOUDFLARED.encode()).hexdigest())
  env = {
    **os.environ,
    "CARROT_REMOTE_DIR": str(remote),
    "CARROT_REMOTE_PID_FILE": str(tmp_path / "wd.pid"),
    "CARROT_REMOTE_LOCK_FILE": str(tmp_path / "wd.lock"),
    "CARROT_REMOTE_LOG_FILE": str(tmp_path / "wd.log"),
    "CARROT_REMOTE_POLL_S": "0.1",
    "FAKE_LOG": str(fake_log),
  }
  script = Path(BASEDIR) / "scripts" / "carrot_remote_watchdog.sh"
  proc = subprocess.Popen(["bash", str(script)], env=env, start_new_session=True)
  try:
    time.sleep(0.5)
    assert lines(fake_log) == [], "nothing runs while remote access is off"

    (remote / "tunnel_token").write_text("tok-1")
    time.sleep(0.4)
    assert lines(fake_log) == [], "a token alone does not start the connector"

    (remote / "enabled").write_text("1")
    assert wait_for(lambda: any("token=tok-1" in ln for ln in lines(fake_log)))
    started = [ln for ln in lines(fake_log) if "args=" in ln]
    assert len(started) == 1
    assert f"args=tunnel --no-autoupdate --loglevel warn --config {remote}/config.yml run" in started[0]
    assert "tok-1" not in started[0].split("token=")[0], "token is not on the command line"

    time.sleep(0.3)
    later = os.stat(remote / "tunnel_token").st_mtime + 10
    (remote / "tunnel_token").write_text("tok-2")
    os.utime(remote / "tunnel_token", (later, later))
    assert wait_for(lambda: any("token=tok-2" in ln for ln in lines(fake_log)))
    assert any(ln.endswith("stopped") for ln in lines(fake_log)), "old connector stopped on token change"

    (remote / "enabled").unlink()
    assert wait_for(lambda: sum(ln.endswith("stopped") for ln in lines(fake_log)) >= 2)

    second = subprocess.run(["bash", str(script)], env=env, timeout=5)
    assert second.returncode == 0, "a second watchdog exits at once"
  finally:
    os.killpg(proc.pid, signal.SIGTERM)
    proc.wait(timeout=10)
  time.sleep(0.3)
  ps = subprocess.run(["pgrep", "-f", str(fake)], capture_output=True, text=True)
  assert ps.stdout.strip() == "", "connector does not outlive the watchdog"


def test_connector_with_wrong_digest_never_starts(tmp_path):
  remote = tmp_path / "remote"
  remote.mkdir()
  fake = remote / "cloudflared"
  fake.write_text(FAKE_CLOUDFLARED)
  fake.chmod(0o755)
  fake_log = tmp_path / "fake.log"
  (remote / "config.yml").write_text("ingress: []\n")
  (remote / "cloudflared.sha256").write_text("0" * 64)
  (remote / "tunnel_token").write_text("tok")
  (remote / "enabled").write_text("1")
  env = {
    **os.environ,
    "CARROT_REMOTE_DIR": str(remote),
    "CARROT_REMOTE_PID_FILE": str(tmp_path / "wd.pid"),
    "CARROT_REMOTE_LOCK_FILE": str(tmp_path / "wd.lock"),
    "CARROT_REMOTE_LOG_FILE": str(tmp_path / "wd.log"),
    "CARROT_REMOTE_POLL_S": "0.1",
    "FAKE_LOG": str(fake_log),
  }
  script = Path(BASEDIR) / "scripts" / "carrot_remote_watchdog.sh"
  proc = subprocess.Popen(["bash", str(script)], env=env, start_new_session=True)
  try:
    assert wait_for(lambda: "digest mismatch" in (tmp_path / "wd.log").read_text() if (tmp_path / "wd.log").exists() else False)
    assert lines(fake_log) == []
  finally:
    os.killpg(proc.pid, signal.SIGTERM)
    proc.wait(timeout=10)


def test_connector_output_goes_through_a_bounded_pipe(tmp_path):
  remote = tmp_path / "remote"
  remote.mkdir()
  fake = remote / "cloudflared"
  fake.write_text(FAKE_CLOUDFLARED)
  fake.chmod(0o755)
  fake_log = tmp_path / "fake.log"
  log = tmp_path / "wd.log"
  (remote / "config.yml").write_text("ingress: []\n")
  (remote / "cloudflared.sha256").write_text(hashlib.sha256(FAKE_CLOUDFLARED.encode()).hexdigest())
  (remote / "tunnel_token").write_text("tok")
  (remote / "enabled").write_text("1")
  env = {
    **os.environ,
    "CARROT_REMOTE_DIR": str(remote),
    "CARROT_REMOTE_PID_FILE": str(tmp_path / "wd.pid"),
    "CARROT_REMOTE_LOCK_FILE": str(tmp_path / "wd.lock"),
    "CARROT_REMOTE_LOG_FILE": str(log),
    "CARROT_REMOTE_POLL_S": "0.1",
    "FAKE_LOG": str(fake_log),
    "FAKE_SPAM": "1",
  }
  script = Path(BASEDIR) / "scripts" / "carrot_remote_watchdog.sh"
  proc = subprocess.Popen(["bash", str(script)], env=env, start_new_session=True)
  try:
    assert wait_for(lambda: any("stdout=" in ln for ln in lines(fake_log)))
    assert any(ln.endswith("stdout=pipe") for ln in lines(fake_log)), "connector never writes the log file directly"
    time.sleep(8)
    assert log.stat().st_size <= 1048576 + 4096
  finally:
    os.killpg(proc.pid, signal.SIGTERM)
    proc.wait(timeout=10)
