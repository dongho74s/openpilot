"""Why the comma went off last time and the car voltage just before, for the next drive's log.

The params that ask for a restart are gone after it and a power cut leaves nothing at all, so each session leaves small files:
  boot.json     which boot this is and its commit                      (manager, once)
  alive.json    voltage and ignition, every 10 s and at every big drop (hardwared)
  exit.json     why the manager stopped                                (manager)
  request.json  who asked for the restart                              (whoever asks)
The next boot turns them into the LastRestart param, which every log carries in its initData, and removes them. Only the standard
library, so that the reboot helper can use it too. A record is never worth a boot, a restart or the battery protection: nothing
here raises, and nothing waits for the disk except threads of its own."""
from collections import deque
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time

FOLDER = Path("/data/hl-restart")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
PSTORE = Path("/sys/fs/pstore")
PARAM = "LastRestart"
AGNOS_PARAMS = {"LastPowerDropDetected": "agnosPowerDrop", "LastAgnosPowerMonitorShutdown": "agnosShutdown"}  # written by the OS

SAVE_S, SAVE_PARKED_S = 10, 60  # ignition on, off
DROP_MV = 1000                  # saved at once: the next sample may never come
EXTRA_SAVES, EXTRA_S = 10, 60   # at most this many for drops, and for the ignition, whatever they do
RETRY_S = 5                     # after a save that failed
LOW_WINDOW_S = 60
CAUSED_WITHIN_S = 60            # a request the session outlived by more than this did not end it


def on_device():
  return Path("/AGNOS").exists() or Path("/TICI").exists()


def boot_id():
  return BOOT_ID.read_text().strip()


def _read(name):
  """{} for a file that is missing, cut or not ours."""
  try:
    value = json.loads((FOLDER / name).read_text())
    return value if isinstance(value["boot"], str) and isinstance(value["uptime"], (int, float)) else {}
  except (OSError, ValueError, KeyError, TypeError):
    return {}


def _write(name, value):
  """Survives a power cut right after it, and one during it leaves the old file."""
  FOLDER.mkdir(exist_ok=True)
  tmp = FOLDER / f"{name}.{os.getpid()}.{threading.get_ident()}.tmp"
  with open(tmp, "w") as f:
    json.dump(value, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, FOLDER / name)
  fd = os.open(FOLDER, os.O_RDONLY)
  try:
    os.fsync(fd)
  finally:
    os.close(fd)


def _in_background(work, *args):
  """None when no thread can be started."""
  def run():
    try:
      work(*args)
    except Exception:
      pass
  try:
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread
  except Exception:
    return None


_request_lock = threading.Lock()


def request(by):
  """Call right before asking for a restart, or for a poweroff with a name that ends in _poweroff. Does not wait."""
  def work(value):
    with _request_lock:
      last = _read("request.json")
      if last.get("boot") == value["boot"] and last["uptime"] > value["uptime"]:
        return
      _write("request.json", value)
    time.sleep(CAUSED_WITHIN_S)   # Still on: it was not carried out
    with _request_lock:
      if _read("request.json") == value:
        (FOLDER / "request.json").unlink()
  try:
    if on_device():
      _in_background(work, {"boot": boot_id(), "uptime": time.monotonic(), "by": by})
  except Exception:
    pass


_exit_noted = False


def note_exit(reason, voltage=None, keep=False):
  """The manager stops for this reason. voltage: (mV, when it was received). keep: not when it already said why. Does not wait."""
  global _exit_noted
  try:
    if on_device() and not (keep and _exit_noted):
      _exit_noted = True
      mv, at = voltage or (None, None)
      _in_background(_write, "exit.json", {"boot": boot_id(), "uptime": time.monotonic(), "reason": reason, "voltage": mv, "voltageAt": at})
  except Exception:
    pass


class SessionRecorder:
  """hardwared's part. update() only compares numbers; the disk is a thread's work."""
  def __init__(self, clock=time.monotonic):
    self.boot = None
    try:
      self.clock = clock
      self.pending = deque(maxlen=1)   # The newest wins when the disk is slow
      self.wake = threading.Event()
      self.failed = False
      self.recent, self.drops, self.changes = deque(), deque(), deque()
      self.voltage = self.voltage_at = self.peak = None
      self.saved_at = self.saved_state = self.saved_voltage_at = None
      boot = boot_id() if on_device() else None
      if boot and _in_background(self._save):
        # hardwared was restarted: its first save must not lose the voltage
        last = _read("alive.json")
        if last.get("boot") == boot and last.get("voltage"):
          self.voltage, self.voltage_at = self.peak, _ = last["voltage"], last["voltageAt"]
        self.boot = boot
    except Exception:
      pass

  def update(self, voltage_mv, ignition, onroad):
    try:
      if self.boot:
        self._update(int(voltage_mv or 0), (bool(ignition), bool(onroad)), self.clock())
    except Exception:
      pass

  def _update(self, voltage, state, now):
    if voltage > 0:
      self.voltage, self.voltage_at = voltage, now
      self.recent.append((now, voltage))
      self.peak = max(self.peak or 0, voltage)
    while self.recent and now - self.recent[0][0] > LOW_WINDOW_S:
      self.recent.popleft()

    every = SAVE_S if state[0] else SAVE_PARKED_S
    due = self.saved_at is None or now - self.saved_at >= (RETRY_S if self.failed else every)
    # A save without a voltage does not count for the voltage
    due |= voltage > 0 and (self.saved_voltage_at is None or now - self.saved_voltage_at >= every)
    for happened, saves in ((voltage > 0 and self.peak - voltage >= DROP_MV, self.drops), (state != self.saved_state, self.changes)):
      while saves and now - saves[0] > EXTRA_S:
        saves.popleft()
      if happened and not due and len(saves) < EXTRA_SAVES:
        saves.append(now)
        due = True
    if due:
      self.saved_at, self.saved_state, self.saved_voltage_at, self.failed = now, state, self.voltage_at, False
      self.peak = voltage or self.peak   # Drops count from the highest since the last save, not from what was saved
      self.pending.append({"boot": self.boot, "uptime": now, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "ignition": state[0], "onroad": state[1], "voltage": self.voltage, "voltageAt": self.voltage_at,
                           "low": min((v for _, v in self.recent), default=None)})
      self.wake.set()

  def _save(self):
    while True:
      self.wake.wait()
      self.wake.clear()
      self._save_newest()

  def _save_newest(self):
    try:
      _write("alive.json", self.pending.pop())
    except IndexError:
      pass
    except Exception:
      self.failed = True   # update() asks again


def last_console():
  """How the last kernel ended, from memory that a restart keeps: "Restarting system" when it was told to. A power cut leaves nothing."""
  try:
    text = "".join(path.read_text(errors="replace") for path in sorted(PSTORE.glob("console-ramoops*")))
    found = re.findall(r"Kernel panic", text) or re.findall(r"reboot: (Restarting system|Power down)", text)
    return {"kernel": found[-1]} if found else {}
  except Exception:
    return {}


def power_chip():
  """Why the hardware came on and went off, from the kernel log of this boot."""
  facts = {}
  try:
    log = subprocess.run(["journalctl", "-k", "-b", "--no-pager", "-o", "cat"], capture_output=True, text=True, errors="replace", timeout=10).stdout
    # SID0 is the main power chip. Its "Unknown power-off reason" stays out.
    for key, pattern in (("powerOn", r"PMIC@SID0:? Power-on reason: Triggered from (.+)"),
                         ("powerOff", r"PMIC@SID0:? Power-off reason: Triggered from (.+)")):
      found = re.search(pattern, log)
      if found:
        facts[key] = found[1].strip()[:100]
  except Exception:
    pass
  return facts


def cause(reason, by, facts):
  """A request alone is no cause: a restart also stops the manager or ends the last console."""
  kernel = facts.get("kernel")
  if kernel == "Kernel panic":
    return "kernel_panic"
  if reason and reason.startswith("AutomaticShutdown "):
    return reason.split()[1]                     # low_voltage, offroad_timeout
  if reason in ("DoShutdown", "DoReboot", "DoUninstall"):
    return "poweroff" if reason == "DoShutdown" else "reboot"
  if by and (reason or kernel):
    return "poweroff" if by.endswith("_poweroff") else "reboot"
  # On a 'warm' boot the power never went: the power chip still tells of an earlier cut (seen on a comma 3X, 12/27/2026)
  cut = "'warm'" not in facts.get("powerOn", "") and ("SMPL" in facts.get("powerOn", "") or "UVLO" in facts.get("powerOff", ""))
  if facts.get("agnosPowerDrop") or not (reason or kernel) and cut:
    return "power_loss"
  if reason or kernel or facts.get("agnosShutdown"):
    return "system_stop"                         # the OS: `sudo reboot`, its update or its own power monitor
  return "unexpected"


def describe(session, alive, exited, asked, told, commit, facts):
  """LastRestart from what the last session left. told: the manager's reason in its param, for when exit.json was not finished."""
  # The files are removed at each start of the manager, so one of another boot is of a later one that could not write its boot.json
  later = next((part for part in (alive, exited, asked) if part and part["boot"] != session.get("boot")), None)
  if later:
    session = {"boot": later["boot"], "uptime": later["uptime"], "commit": session.get("commit")}
  alive, exited, asked = (part if part and part["boot"] == session["boot"] else {} for part in (alive, exited, asked))
  end = max(part.get("uptime", 0) for part in (session, alive, exited, asked))
  exited, asked = (part if part and end - part["uptime"] <= CAUSED_WITHIN_S else {} for part in (exited, asked))
  reason = exited.get("reason")
  if told and reason in (None, "system_stop"):
    reason = told
  if not session and not told:
    return {"cause": "no_record", **facts}
  record = {"cause": cause(reason, asked.get("by"), facts), "by": asked.get("by"), "exit": reason,
            "ignition": alive.get("ignition"), "onroad": alive.get("onroad"), "lastSeen": alive.get("time"), "uptime": round(end) or None,
            **facts}
  if session.get("commit"):
    record |= {"commit": session["commit"][:9], "updated": session["commit"] != commit}
  voltages = [(part["voltageAt"], part["voltage"]) for part in (alive, exited) if part.get("voltage")]
  if voltages:
    at, voltage = max(voltages)
    record |= {"volts": round(voltage / 1000, 2), "voltsAge": round(end - at, 1),
               "lowVolts": round(min([v for _, v in voltages] + [alive.get("low") or voltage]) / 1000, 2)}
  return {key: value for key, value in record.items() if value is not None}


_power_chip = None


def begin_session(params, commit):
  """manager_init, before it clears the params of the last session: writes that session's record and starts this one. A restart of
  only the manager keeps the record. What the power chip says follows with add_power_chip()."""
  global _power_chip, _exit_noted
  _exit_noted = False
  if not on_device():
    return
  boot = boot_id()
  session, alive, exited, asked = (_read(name) for name in ("boot.json", "alive.json", "exit.json", "request.json"))
  same = boot in (part.get("boot") for part in (session, alive, exited))
  used = ["exit.json"]                    # In the same boot too: what stopped the last manager did not end the boot
  if same or asked.get("boot") != boot:   # Carrot Web runs before the manager and may already ask for the next restart
    used.append("request.json")
  else:
    asked = {}
  if not same:
    used.append("alive.json")
    record = {"cause": "no_record"}       # Never the record of an older restart
    try:
      facts = last_console() | {name: str(params.get(key))[:100] for key, name in AGNOS_PARAMS.items() if params.get(key)}
      told = str(params.get("LastManagerExitReason") or "").split()
      told = " ".join(told[:2 if told[:1] == ["AutomaticShutdown"] else 1])
      chip = {}

      def describe_with_chip():
        return describe(session, alive, exited, asked, told, commit, facts | chip)
      record = describe_with_chip()
      _power_chip = _in_background(lambda: chip.update(power_chip())), chip, describe_with_chip
    except Exception:
      pass
    params.put(PARAM, record)
  for left in [*(FOLDER / name for name in used), *FOLDER.glob("*.tmp")]:
    left.unlink(missing_ok=True)
  if session.get("boot") != boot:
    _in_background(_write, "boot.json", {"boot": boot, "commit": commit, "uptime": time.monotonic()})


def add_power_chip(params, log):
  """The manager's loop: reading the kernel log takes a moment, and no boot waits for it. Here and not in the thread, because a
  process forked while a thread writes a param would keep the lock of all params."""
  global _power_chip
  if _power_chip is None or _power_chip[0] is not None and _power_chip[0].is_alive():
    return
  (_, chip, describe_with_chip), _power_chip = _power_chip, None
  try:
    record = describe_with_chip()
    if chip:
      params.put(PARAM, record)
    log({"event": "last restart", **record})
  except Exception:
    pass
