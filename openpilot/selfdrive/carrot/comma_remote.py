"""Re-register the opted-in, persistent remote-access service on AGNOS boot."""
from pathlib import Path
import subprocess
import sys
import time

HELPER = Path(__file__).resolve().parents[3] / 'tools/jetlink/setup_comma_remote.py'
DIRECTORY = Path('/data/hl-comma-remote')   # setup_comma_remote.py: there only once it was installed
UNIT = 'hl-comma-tailscaled.service'
INTERVAL_S = 30.

# Each check used to run `sudo python3 setup_comma_remote.py start` every 30 s, installed or not: a 20-40 MB Python
# start-up and three journal lines every time, on a comma 4 already near lowMemory (Traverse, 2026-12-13). Now the
# 30 s check is a file test and `systemctl is-active`; the helper runs only when the installed service is down.


def unit_active(run=subprocess.run) -> bool:
  try:
    return run(['systemctl', 'is-active', '--quiet', UNIT], timeout=10).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


def step(run=subprocess.run, installed=DIRECTORY.exists) -> bool:
  """One check; returns whether the helper had to be started."""
  if not installed() or unit_active(run):
    return False
  result = run(['sudo', '-n', sys.executable, str(HELPER), 'start'], capture_output=True, text=True, timeout=130)
  if result.returncode:
    print('Remote access service unavailable: ' + (result.stderr or result.stdout)[-800:], flush=True)
  return True


def main():
  while True:
    try:
      step()
    except (OSError, subprocess.SubprocessError) as error:
      print(f'Remote access check failed: {error}', flush=True)
    time.sleep(INTERVAL_S)


if __name__ == '__main__':
  main()
