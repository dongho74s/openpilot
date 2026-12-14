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
import time
from pathlib import Path

JOURNAL_DROPIN = Path("/run/systemd/journald.conf.d/50-openpilot-ram.conf")
JOURNAL_APPLIED = Path("/run/openpilot-ram-logs.applied")   # journald restarted with the setting in this boot
JOURNAL_CONF = "[Journal]\nRuntimeMaxUse=16M\nRuntimeMaxFileSize=4M\nForwardToSyslog=no\n"
RSYSLOG_UNITS = ("rsyslog.service", "syslog.socket")
RSYSLOG_FILES = ("syslog", "kern.log", "auth.log", "user.log", "cron.log", "mail.log")
TIMEOUT_S = 15
ATTEMPTS, RETRY_S = 5, 60.0


def _rc(run, *cmd: str, stdin: str | None = None) -> int | None:
  try:
    return run(["sudo", "-n", *cmd], input=stdin, capture_output=True, text=True, timeout=TIMEOUT_S).returncode
  except (OSError, subprocess.SubprocessError):
    return None


def _sudo(run, *cmd: str, stdin: str | None = None) -> bool:
  return _rc(run, *cmd, stdin=stdin) == 0


def _out(run, *cmd: str) -> str | None:
  try:
    result = run(["sudo", "-n", *cmd], input=None, capture_output=True, text=True, timeout=TIMEOUT_S)
  except (OSError, subprocess.SubprocessError):
    return None
  return result.stdout.strip() if result.returncode == 0 else None


def _read(path: Path) -> str | None:
  try:
    return path.read_text()
  except OSError:
    return None


def limit_ram_logs(run=subprocess.run, dropin: Path = JOURNAL_DROPIN, var_log: str = "/var/log",
                   applied: Path = JOURNAL_APPLIED) -> list[str]:
  """Returns what it changed. Safe to call again: journald restarts until one restart with the setting worked."""
  changed = []
  if _read(dropin) != JOURNAL_CONF or _read(applied) != JOURNAL_CONF:
    if (_sudo(run, "mkdir", "-p", str(dropin.parent)) and _sudo(run, "tee", str(dropin), stdin=JOURNAL_CONF) and
        _sudo(run, "systemctl", "restart", "systemd-journald") and _sudo(run, "tee", str(applied), stdin=JOURNAL_CONF)):
      changed.append("journal")
  _sudo(run, "journalctl", "--vacuum-size=16M")   # archived files over the new size

  # --runtime: masked until the next boot only, so journald forwarding and AGNOS updates are left as they were.
  # The files go only once rsyslog has really stopped: deleting a file it still writes would keep the RAM in use.
  _sudo(run, "systemctl", "mask", "--runtime", *RSYSLOG_UNITS)
  _sudo(run, "systemctl", "stop", *RSYSLOG_UNITS)
  # is-active also fails while rsyslog is still deactivating (stop timed out) and has its files open
  if _out(run, "systemctl", "show", "-p", "ActiveState", "--value", "rsyslog.service") in ("inactive", "failed"):
    changed.append("rsyslog")
    names = []
    for name in RSYSLOG_FILES:
      names += ["-name", name, "-o", "-name", f"{name}.[0-9]*", "-o"]   # the file and logrotate's numbered copies
    if _sudo(run, "find", var_log, "-maxdepth", "1", "-type", "f", "(", *names[:-1], ")", "-delete"):
      changed.append("var_log")
  return changed


def limit_ram_logs_until_done(limit=limit_ram_logs, applied: Path = JOURNAL_APPLIED, attempts: int = ATTEMPTS,
                              retry_s: float = RETRY_S, sleep=time.sleep) -> bool:
  """hardwared runs for the whole boot, so a failed journald restart or rsyslog stop is retried here a few times."""
  for attempt in range(attempts):
    if {"rsyslog", "var_log"} <= set(limit()) and _read(applied) == JOURNAL_CONF:
      return True
    if attempt + 1 < attempts:
      sleep(retry_s)
  return False


def limit_ram_logs_in_background() -> threading.Thread:
  thread = threading.Thread(target=limit_ram_logs_until_done, name="ram_logs", daemon=True)
  thread.start()
  return thread
