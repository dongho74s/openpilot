"""Keep AGNOS's system logs from filling the comma's RAM.

AGNOS keeps the systemd journal in /run (tmpfs; journald caps it at 10% of /run, about 67 MB on the comma 4) and
rsyslog writes the same messages again to /var/log (tmpfs; 4 x 10 MB per file, varwatch empties it only at 70% of
128 MB). On the Traverse comma 4 the two held 110 MB after 9 hours (2026-12-13): shared memory grew 69 MB over a day
of drives, and lowMemory came on with only about 115 MB of headroom at the start of a drive.

openpilot's journald process already copies every journal entry into the logs, so the RAM copies need only a short
window: 16 MB of journal and no rsyslog. All of this lives in /run, so a reboot puts AGNOS's own setup back."""
from __future__ import annotations

import subprocess
import threading
from pathlib import Path

JOURNAL_DROPIN = Path("/run/systemd/journald.conf.d/50-openpilot-ram.conf")
JOURNAL_CONF = "[Journal]\nRuntimeMaxUse=16M\nRuntimeMaxFileSize=4M\nForwardToSyslog=no\n"
RSYSLOG_UNITS = ("rsyslog.service", "syslog.socket")
RSYSLOG_FILES = ("syslog", "kern.log", "auth.log", "user.log", "cron.log", "mail.log")
TIMEOUT_S = 15


def _sudo(run, *cmd: str, stdin: str | None = None) -> bool:
  try:
    return run(["sudo", "-n", *cmd], input=stdin, capture_output=True, text=True, timeout=TIMEOUT_S).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


def limit_ram_logs(run=subprocess.run, dropin: Path = JOURNAL_DROPIN, var_log: str = "/var/log") -> list[str]:
  """Returns what it changed. Safe to call again: the journal restarts only when its setting is not there yet."""
  changed = []
  try:
    current = dropin.read_text()
  except OSError:
    current = None
  if current != JOURNAL_CONF:
    if (_sudo(run, "mkdir", "-p", str(dropin.parent)) and _sudo(run, "tee", str(dropin), stdin=JOURNAL_CONF) and
        _sudo(run, "systemctl", "restart", "systemd-journald")):
      changed.append("journal")
  _sudo(run, "journalctl", "--vacuum-size=16M")   # archived files over the new size

  # --runtime: masked until the next boot only, so journald forwarding and AGNOS updates are left as they were
  if _sudo(run, "systemctl", "mask", "--runtime", *RSYSLOG_UNITS):
    _sudo(run, "systemctl", "stop", *RSYSLOG_UNITS)
    changed.append("rsyslog")
  names = []
  for name in RSYSLOG_FILES:
    names += ["-name", name, "-o", "-name", f"{name}.*", "-o"]
  if _sudo(run, "find", var_log, "-maxdepth", "1", "-type", "f", "(", *names[:-1], ")", "-delete"):
    changed.append("var_log")
  return changed


def limit_ram_logs_in_background() -> threading.Thread:
  thread = threading.Thread(target=limit_ram_logs, name="ram_logs", daemon=True)
  thread.start()
  return thread
