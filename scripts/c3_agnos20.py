#!/usr/bin/env python3
"""Try AGNOS 20.8 on one comma three (C3). Every other C3 stays on 19.8.

  python3 scripts/c3_agnos20.py on       write 20.8 to the unused slot, then reboot into it
  python3 scripts/c3_agnos20.py off      go back to 19.8 (still on the other slot, nothing to download)
  python3 scripts/c3_agnos20.py status   what runs now, for a report
  python3 scripts/c3_agnos20.py off --now   the same as off when openpilot hangs, over SSH only

The kernel is the C3 build of the AGNOS 20.8 that C3X and C4 already run; the system image is the same file. The five
bootloader images are the ones of 19.8. AGNOS 20.8 no longer sets up the C3's own pins, so launch_chffrplus.sh calls
"boot" to do it. The slot is not marked good until openpilot has run on it with a panda for a minute ("watch"), so 20.8
is left again after three starts without that: here when Linux comes up, by the bootloader when it does not.

One file, TRIAL, holds it all. Only "on" creates it, right before it switches slots, and 19.8 starting again removes it.
Without it the launcher and the updater want 19.8 on every C3, as before.
"""
from contextlib import contextmanager, nullcontext
import ctypes
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import traceback
import urllib.request
import hashlib

REPO = Path(__file__).resolve().parents[1]
TICI_DIR = REPO / "openpilot/system/hardware/tici"
OLD_VERSION = "19.8-carrot-bt1"
NEW_VERSION = "20.8-carrot-bt1"
MANIFESTS = {OLD_VERSION: TICI_DIR / "agnos-tici.json", NEW_VERSION: TICI_DIR / "agnos-tici-20.json"}

# phase: testing, confirmed (the slot is marked good) or returning (19.8 is selected for the next start)
TRIAL = Path("/data/hlpilot/agnos20-c3")  # also read by launch_env.sh, launch_chffrplus.sh and updated.py
LOG = Path("/data/hlpilot/agnos20-c3.log")
LOCK = Path("/data/hlpilot/agnos20-c3.lock")  # holds the process id too, for openpilot/system/hardware/automatic_shutdown.py
PACKAGES = Path("/data/hlpilot/agnos20-c3.packages")  # 20.8 ran here, so pydeps may hold its raylib
STAGING = Path("/data/safe_staging")
PARAMS = Path("/data/params/d")
PARKED = Path("/dev/shm/carrot_parked.json")  # openpilot/system/manager/parked.py rewrites it twice a second
PARKED_FRESH_S = 2
REPO_LOCK = Path("/tmp/carrot_repo_update.lock")  # openpilot/common/repo_update.py
AGNOS_LOCK = Path("/tmp/agnos-update.lock")  # agnos.py holds it until it has switched slots
# These go on when the manager is killed: one sends to the car, the other downloads an update.
CONTROLS, UPDATED = "openpilot.selfdrive.car.card", "openpilot.system.updated.updated"
INSTALL_POLL_S = 5
LOCK_WAIT_S = 30  # the web settings also take REPO_LOCK for a moment to look for an update
MODEL = Path("/sys/firmware/devicetree/base/model")
VERSION = Path("/VERSION")
GPIO = Path("/sys/class/gpio")
USB = Path("/sys/bus/usb/devices")
PARTITIONS = Path("/dev/disk/by-partlabel")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
PROC = Path("/proc")
# A login shell finds the system python3, which has neither requests nor the Params library.
PYTHON = next((p for p in ("/usr/local/venv/bin/python3",) if os.access(p, os.X_OK)), sys.executable)

C3_PINS = (30, 32, 33, 1264)  # USB hub reset (panda, modem), GPS reset, GPS safeboot, power alert: as AGNOS 19.8
HUB_RST_N = 30
GPS_PINS = (32, 33)
POWER_ALERT = 1264
PANDA_IDS = {(v, p) for v in ("bbaa", "3801") for p in ("ddcc", "ddee")} | {("0483", "df11")}
MAX_UNCONFIRMED_BOOTS = 3
HEALTHY_SECONDS = 60
MIN_FREE_BYTES = 2_000_000_000
# What a report must not pass on: a login or the query in an address, an IPv4 address, an IPv6 or hardware address (a time has fewer colons), a VIN
PRIVATE = re.compile(r"(?<=://)[^/\s@]+(?=@)|(?<=\S)[?#]\S+|\b\d{1,3}(?:\.\d{1,3}){3}\b|(?<![\w:])(?:[0-9a-fA-F]{0,4}:){3,7}[0-9a-fA-F]{0,4}(?![\w:])|"
                     r"(?<![\w:])[0-9a-fA-F:]*::[0-9a-fA-F:]*(?![\w:])|\b[A-HJ-NPR-Z0-9]{17}\b")
# Exit codes of "boot", read by launch_chffrplus.sh. While 20.8 is tried, a crash counts as UNCONFIRMED.
UNCONFIRMED, REBOOT = 10, 11
# ./pandad also runs while it is still looking for its panda, so listen for one.
PANDA_ANSWERS = """
import sys, time
import openpilot.cereal.messaging as messaging
sm, seen, end = messaging.SubMaster(["pandaStates"]), 0, time.monotonic() + 10
while seen < 5 and time.monotonic() < end:
  sm.update(1000)
  seen += sm.updated["pandaStates"] and sm.valid["pandaStates"] and any(str(p.pandaType) != "unknown" for p in sm["pandaStates"])
sys.exit(seen < 5)
"""
REQUEST_REBOOT = "from openpilot.common.params import Params; Params().put_bool('DoReboot', True)"  # manager stops everything first


class TrialError(Exception):
  pass


class NotOld(TrialError):
  pass


def say(text: str) -> None:
  try:
    print(text, flush=True)
  except OSError:
    # The terminal is gone; what was started still has to be finished.
    try:
      sys.stdout = open(os.devnull, "w")
    except OSError:
      pass


def log(text: str) -> None:
  say(text)
  try:
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a", encoding="utf-8") as f:
      f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
  except OSError:
    pass


def read(path: Path) -> str:
  try:
    return path.read_text(encoding="utf-8", errors="replace").strip("\0\r\n ")
  except OSError:
    return ""


def is_c3() -> bool:
  return read(MODEL).lower().removeprefix("comma ") in ("tici", "c3")


def load_trial() -> dict:
  try:
    trial = json.loads(TRIAL.read_text(encoding="utf-8"))
    return trial if isinstance(trial, dict) else {}
  except (FileNotFoundError, ValueError):
    return {}


def save_trial(**trial) -> None:
  TRIAL.parent.mkdir(parents=True, exist_ok=True)
  tmp = TRIAL.with_suffix(".tmp")
  with tmp.open("w", encoding="utf-8") as f:
    json.dump(trial, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, TRIAL)
  os.sync()


def end_trial(reason: str) -> None:
  TRIAL.unlink(missing_ok=True)
  os.sync()
  log(reason)


def sudo(*args: str, text: str | None = None) -> subprocess.CompletedProcess:
  return subprocess.run(["sudo", *args], input=text, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)


def openpilot_python(code: str) -> bool:
  env = os.environ | {"PYTHONPATH": f"{REPO / 'pydeps'}:{REPO}"}
  return subprocess.run([PYTHON, "-c", code], cwd=REPO, env=env, stderr=subprocess.DEVNULL).returncode == 0


# *** slots ***

def current_slot() -> str:
  slot = sudo("abctl", "--boot_slot").stdout.strip()
  if slot not in ("_a", "_b"):
    raise TrialError(f"지금 부팅한 슬롯을 알 수 없어요: {slot!r}")
  return slot


def other_slot() -> str:
  return "_b" if current_slot() == "_a" else "_a"


def set_active(slot: str) -> None:
  out = ""
  for _ in range(5):
    out = sudo("abctl", "--set_active", "01"["_a _b".split().index(slot)]).stdout
    if "No such file or directory" not in out and "lun as boot lun" in out:
      return
    time.sleep(1)
  raise TrialError(f"부팅 슬롯을 바꾸지 못했어요: {out.strip()}")


def raw_hash(path: Path, size: int) -> str:
  digest = hashlib.sha256()
  with path.open("rb") as f:
    while size > 0 and (chunk := f.read(min(1024 * 1024, size))):
      digest.update(chunk)
      size -= len(chunk)
  if size:
    raise TrialError(f"{path.name}를 끝까지 읽지 못했어요")
  return digest.hexdigest()


def slot_version(slot: str) -> str:
  mount = Path("/tmp/c3-agnos20-other-slot")
  mount.mkdir(exist_ok=True)
  result = sudo("mount", "-o", "ro,noload", str(PARTITIONS / f"system{slot}"), str(mount))
  if result.returncode != 0:
    raise TrialError(f"system{slot}를 읽지 못했어요: {result.stdout.strip()}")
  try:
    return (mount / "VERSION").read_text(encoding="utf-8").strip()
  finally:
    sudo("umount", str(mount))


def changed_image(slot: str) -> str:
  """The part of this slot that is not what 19.8 installs, or empty."""
  for part in json.loads(MANIFESTS[OLD_VERSION].read_text(encoding="utf-8")):
    # The system image is mounted read-write once for the boot logo, so its own hash no longer matches.
    if part["full_check"] and raw_hash(PARTITIONS / f"{part['name']}{slot}", part["size"]) != part["hash_raw"].lower():
      return f"{part['name']}{slot}가 19.8 것이 아니에요"
  return ""


def old_slot_problem(slot: str) -> str:
  """What on this slot is not 19.8; empty when it can be started. Raises when that cannot be read."""
  if problem := changed_image(slot):
    return problem
  found = slot_version(slot)
  return "" if found == OLD_VERSION else f"system{slot}가 19.8이 아니에요 ({found or '버전 없음'})"


def drop_new_raylib() -> None:
  """The launcher put raylib for 20.8 into pydeps, where it would hide the one 19.8 brings."""
  pydeps = REPO / "pydeps"
  if (pydeps / "comma_deps_raylib-6.0.0.1.post103.dist-info").is_dir():
    log("20.8용 화면 라이브러리를 치워요")
    for name in ("raylib", "pyray", "comma_deps_raylib-6.0.0.1.post103.dist-info"):  # cut short, the next start carries on
      if (pydeps / name).exists():
        shutil.rmtree(pydeps / name)
  PACKAGES.unlink()


def go_back() -> None:
  """Start 19.8 from the other slot next. NotOld: that slot holds something else. Once it is selected nothing fails here."""
  other = other_slot()
  if problem := old_slot_problem(other):
    raise NotOld(problem)
  set_active(other)
  try:
    # The file stays until 19.8 runs, so that the updater does not touch the slot just selected.
    save_trial(phase="returning", boot_id=read(BOOT_ID))
  except OSError:
    pass


# *** hardware ***

def setup_pins() -> list[str]:
  """The C3 pins that gpio.service set up on 19.8 and boot.sh of 20.8 leaves out. A pin already set up is not touched."""
  failed = []
  for pin in C3_PINS:
    node = GPIO / f"gpio{pin}"
    new = not node.is_dir()
    if new:
      sudo("tee", str(GPIO / "export"), text=str(pin))
      for _ in range(100):
        if node.is_dir():
          break
        time.sleep(0.01)
    if not node.is_dir():
      failed.append(str(pin))
      continue
    if new:
      nodes = [str(node), *(str(node / n) for n in ("active_low", "direction", "edge", "value"))]
      sudo("chgrp", "-f", "gpio", *nodes)
      sudo("chmod", "-f", "770", *nodes)
    if pin == HUB_RST_N and (read(node / "direction"), read(node / "value")) != ("out", "1"):
      # One write sets output and level together, so the hub is never held in reset in between.
      sudo("tee", str(node / "direction"), text="high")
      if read(node / "value") != "1":
        failed.append(str(pin))
    if pin == POWER_ALERT and new:
      # It gives up when it starts before its pin is there.
      sudo("systemctl", "reset-failed", "power_drop_monitor")
      sudo("systemctl", "--no-block", "restart", "power_drop_monitor")
  if failed:
    log(f"C3 핀을 못 켰어요: {', '.join(failed)}")
  return failed


def usb_ids() -> set[tuple[str, str]]:
  return {(read(d / "idVendor"), read(d / "idProduct")) for d in USB.glob("*") if (d / "idVendor").exists()}


def pids_of(name: str) -> list[int]:
  return sorted(int(path.parent.name) for path in PROC.glob("[0-9]*/cmdline") if name in read(path).replace("\0", " ").split())


def health() -> dict:
  hub = GPIO / f"gpio{HUB_RST_N}"
  return {
    "manager": pids_of("./manager.py") if parked() else [],  # one that hangs says nothing
    "ui": pids_of("openpilot.selfdrive.ui.ui"),
    "pandad": pids_of("./pandad"),
    "pins": (read(hub / "direction"), read(hub / "value")) == ("out", "1") and
            all(os.access(GPIO / f"gpio{pin}/{name}", os.W_OK) for pin in GPS_PINS for name in ("direction", "value")),
  }


# *** commands ***

def boot() -> int:
  """Launcher, on a C3 that runs 20.8, tries it or has its packages left. An exception here counts as UNCONFIRMED."""
  if not is_c3():
    raise TrialError("기기 이름을 읽지 못했어요")
  version = VERSION.read_text(encoding="utf-8").strip()
  if version == NEW_VERSION:
    setup_pins()
    PACKAGES.parent.mkdir(parents=True, exist_ok=True)
    PACKAGES.touch()
  return only_one(lambda: decide(version))


def decide(version: str) -> int:
  boot_id, trial = BOOT_ID.read_text(encoding="utf-8").strip(), load_trial()
  if version != NEW_VERSION:
    # Unless "on" just switched slots and openpilot was restarted before the device, 20.8 is over.
    if TRIAL.exists() and trial.get("boot_id") != boot_id:
      end_trial("19.8로 돌아와서 20.8 시험을 껐어요. 바로 앞 상태: " + (trial.get("phase") or "알 수 없음"))
    if PACKAGES.exists():
      drop_new_raylib()
    return 0

  if not TRIAL.exists() or trial.get("phase") == "confirmed":
    return 0
  if trial.get("phase") == "returning":
    if trial.get("boot_id") == boot_id:
      return UNCONFIRMED
    return stay("19.8을 골랐는데 켜지지 않았어요")
  boots = trial.get("boots", 0) + (trial.get("boot_id") != boot_id)  # restarting openpilot is not a start of the device
  save_trial(phase="testing", boots=boots, boot_id=boot_id)
  log(f"20.8로 켜졌어요 ({boots}번째, 아직 확인 전)")
  if boots <= MAX_UNCONFIRMED_BOOTS:
    return UNCONFIRMED
  try:
    go_back()
  except NotOld as e:
    return stay(f"다른 슬롯이 19.8이 아니에요: {e}")
  log(f"20.8로 {boots - 1}번 켰는데 정상으로 확인되지 않아 19.8로 돌아가요")
  return REBOOT


def stay(reason: str) -> int:
  # 20.8 is the only slot left that starts, so the bootloader must not give it up. With a reason, "off" installs 19.8 again.
  save_trial(phase="confirmed", reason=reason)
  log(f"20.8을 계속 써요. {reason}")
  return 0


def confirm(seen: dict) -> None:
  if load_trial().get("phase") != "testing":
    return
  if health() != seen:
    raise TrialError("프로그램이 다시 켜져서 아직 확정하지 않아요")
  result = sudo("abctl", "--set_success")
  if result.returncode != 0:
    raise TrialError(f"슬롯을 확정하지 못했어요: {result.stdout.strip()}")
  save_trial(phase="confirmed")
  log("20.8에서 화면과 판다가 정상이라 이 슬롯을 확정했어요")


def watch(poll: float = 5.0) -> None:
  """Mark the slot good once the same manager, UI and pandad have been running for a minute and the panda answers."""
  since, seen = 0.0, None
  while load_trial().get("phase") == "testing":
    now = health()
    if not all(now.values()):
      seen = None
    elif seen != now:
      since, seen = time.monotonic(), now
    elif time.monotonic() - since >= HEALTHY_SECONDS:
      seen = None
      try:
        if openpilot_python(PANDA_ANSWERS):
          only_one(lambda now=now: confirm(now))
          continue
        log("판다가 대답하지 않아서 아직 확정하지 않아요")
      except TrialError as e:
        log(str(e))
    time.sleep(poll)


def require_c3() -> None:
  if not is_c3():
    raise TrialError(f"C3에서만 쓸 수 있어요. 이 기기: {read(MODEL) or '알 수 없음'}")
  if os.geteuid() == 0:
    raise TrialError("sudo 없이 실행해 주세요.")


def parked(fresh: bool = True) -> dict | None:
  """What the manager says about the car now, or None when it says nothing. "allowed": off or in P. IsOnroad is also 0 with the
  ignition on while something keeps openpilot from starting, such as the heat. Not fresh: the last thing it said since the reboot."""
  try:
    state = json.loads(PARKED.read_text())
    return state if (not fresh or 0 <= time.monotonic() - state["t"] <= PARKED_FRESH_S) and "allowed" in state else None
  except (OSError, ValueError, KeyError, TypeError):
    return None


def require_parked(back: bool = False, hung: bool = False) -> None:
  """back: going back must work without a manager and with one that hangs. Neither starts to drive the car, but one that went away
  in a drive leaves the car moving, and what controls it running. hung: IsOnroad may be from before the reboot, since only a running
  manager keeps it true, and the person at the terminal knows about the car."""
  manager, state = pids_of("./manager.py"), parked()
  if not (manager or back):
    raise TrialError("오픈파일럿이 켜진 뒤에 다시 해 주세요.")
  last = state or parked(fresh=False)
  if back and not hung and not (manager and state) and (pids_of(CONTROLS) or last and not last["allowed"]):
    raise TrialError("오픈파일럿이 주행 중에 멈춰서 지금 주차했는지 알 수 없어요. 콤마 전원을 껐다 켠 뒤 다시 해 주세요.")
  # Without a panda the ignition reads as off, which must not keep a C3 on a 20.8 that does not find its panda.
  fine = (state is None or state["allowed"]) if back else state and state["allowed"] and state.get("ignition_heard")
  if not fine or (manager and not hung and read(PARAMS / "IsOnroad") != "0"):
    raise TrialError("주행 중이거나 주차 상태를 알 수 없어요. 시동을 끄고 다시 해 주세요.")


def require_no_restart() -> None:
  """Who restarts the comma by itself looks for LOCK and asks for the restart under this lock (automatic_shutdown.restart_lock).
  LOCK is already ours, so one of the two sees the other."""
  fd = os.open(PARAMS, os.O_RDONLY | os.O_DIRECTORY)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    asked = any(read(PARAMS / name) == "1" for name in ("DoReboot", "DoShutdown", "DoUninstall"))
  finally:
    os.close(fd)
  if asked:
    raise TrialError("콤마가 곧 다시 켜져요. 켜진 뒤에 다시 해 주세요.")


def require_no_update() -> None:
  # The updater writes to the other slot too, and an update that waits for the next start may not know this script.
  if (pids_of("./manager.py") or pids_of(UPDATED)) and read(PARAMS / "UpdaterState") not in ("", "idle"):
    raise TrialError("소프트웨어 업데이트가 진행 중이에요. 끝난 뒤에 다시 해 주세요.")


def update_waits() -> bool:
  """An update that launch_chffrplus.sh would put in place at the next start, by the same conditions."""
  init, git = REPO / ".overlay_init", REPO / ".git"
  if not init.exists() or not (STAGING / "finalized/.overlay_consistent").exists() or (STAGING / "old_openpilot").exists():
    return False
  return not any(path.lstat().st_mtime > init.stat().st_mtime for path in (git, *git.rglob("*")))


def end_with_parent() -> None:
  if sys.platform == "linux":
    ctypes.CDLL(None).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG


def install(command: list[str]) -> bool:
  """Never longer than this process, whose locks tell the others that something is written, and not without a manager: a start of
  openpilot waits five minutes for REPO_LOCK and then stays on its recovery page."""
  process, alone = subprocess.Popen(command, cwd=REPO, preexec_fn=end_with_parent), 0
  while True:
    try:
      return process.wait(INSTALL_POLL_S) == 0
    except subprocess.TimeoutExpired:
      alone = 0 if pids_of("./manager.py") else alone + 1
    if alone >= 3:
      process.terminate()
      process.wait()
      raise TrialError("오픈파일럿이 꺼지거나 다시 켜져서 설치를 멈췄어요. 계속 19.8로 켜져요. 다시 하면 이어서 받아요.")


def reboot() -> None:
  try:
    require_parked(back=True)
    say("재부팅할게요.")
    if pids_of("./manager.py") and openpilot_python(REQUEST_REBOOT):
      time.sleep(60)
      require_parked(back=True)
  except TrialError:
    say("시동이 켜져 있거나 주차했는지 알 수 없어서 지금은 재부팅하지 않아요. 콤마 전원을 껐다 켜면 적용돼요.")
    return
  if sudo("reboot").returncode != 0:
    raise TrialError("재부팅하지 못했어요. 전원을 껐다 켜 주세요.")


def on() -> None:
  require_parked()
  require_no_restart()
  require_no_update()
  version, boot_id = read(VERSION), BOOT_ID.read_text(encoding="utf-8").strip()
  if version == NEW_VERSION:
    raise TrialError("이미 20.8이에요.")
  if version != OLD_VERSION:
    raise TrialError(f"19.8에서만 시작할 수 있어요. 지금: {version or '알 수 없음'}")
  if TRIAL.exists():
    raise TrialError("이미 설치했어요. 다시 켜지면 20.8이에요. 그만두려면 off를 쓰세요.")
  if update_waits():
    raise TrialError("받아 둔 업데이트가 있어요. 재부팅해서 적용한 뒤 다시 해 주세요.")
  if shutil.disk_usage("/data").free < MIN_FREE_BYTES:
    raise TrialError("/data에 2GB가 넘는 여유가 있어야 해요.")
  agnos, manifest = [PYTHON, str(TICI_DIR / "agnos.py")], MANIFESTS[NEW_VERSION]
  for part in json.loads(manifest.read_text(encoding="utf-8")):
    if part["name"] in ("boot", "system"):
      try:
        urllib.request.urlopen(urllib.request.Request(part["url"], method="HEAD"), timeout=20).close()
      except OSError as e:
        raise TrialError(f"{part['name']} 파일을 받을 수 없어요. 인터넷을 확인해 주세요: {e}") from e
  slot, target = current_slot(), other_slot()  # agnos.py takes anything but "_a" for slot b, so make sure first
  if problem := changed_image(slot):
    raise TrialError(f"지금 쓰는 19.8이 배포판과 달라서, 20.8이 안 될 때 돌아올 곳을 확인할 수 없어요: {problem}")

  require_parked()
  require_no_update()
  # agnos.py knows a system image by a mark behind it. 19.8 is larger, so its mark would outlive 20.8 in front of it.
  old_system = next(p for p in json.loads(MANIFESTS[OLD_VERSION].read_text(encoding="utf-8")) if p["name"] == "system")
  with (PARTITIONS / f"system{target}").open("r+b") as f:
    f.seek(old_system["size"])
    f.write(b"\0" * 64)
  say("20.8을 쓰지 않는 슬롯에 받아 설치해요(약 500MB). 지금 쓰는 19.8 슬롯은 그대로예요.")
  if not install([*agnos, str(manifest)]):
    raise TrialError("설치하지 못했어요. 계속 19.8로 켜져요. 같은 명령을 다시 하면 이어서 받아요.")

  require_parked()
  require_no_update()
  if update_waits():
    raise TrialError("그 사이에 업데이트를 받았어요. 재부팅해서 적용한 뒤 다시 해 주세요.")
  save_trial(phase="testing", boots=0, boot_id=boot_id)  # first, so that 20.8 never starts without it
  # Switches slots when all is in place.
  if subprocess.run([*agnos, "--verify", str(manifest)], cwd=REPO, preexec_fn=end_with_parent).returncode != 0:
    set_active(slot)
    end_trial("20.8로 바꾸지 못했어요. 계속 19.8을 써요")
    raise TrialError("같은 명령을 다시 해 보세요.")
  log("20.8 설치 끝. 다시 켜지면 20.8이에요")
  say("첫 부팅은 빌드 때문에 오래 걸릴 수 있어요.\n화면이 안 나오면 전원을 껐다 켜기를 반복하면 19.8로 돌아와요.")
  reboot()


def off(hung: bool = False) -> None:
  require_parked(back=True, hung=hung)
  require_no_update()
  # Whatever installs may have outlived the "on" that started it, and selects the other slot at its end.
  with taken(AGNOS_LOCK, "AGNOS를 설치하는 중이에요. 끝날 때까지 기다린 뒤 다시 해 주세요."):
    require_parked(back=True, hung=hung)
    require_no_update()
    back_to_old()


def back_to_old() -> None:
  version = VERSION.read_text(encoding="utf-8").strip()
  if version != NEW_VERSION:
    if TRIAL.exists():
      set_active(current_slot())  # "on" had already selected the other one
      end_trial("사용자가 20.8 시험을 껐어요")
    say(f"시험은 꺼져 있어요. 지금 AGNOS: {version}")
    return
  if TRIAL.exists():
    failed = load_trial().get("reason")
    try:
      if failed:
        raise NotOld(failed)
      go_back()
    except (TrialError, OSError) as e:
      end_trial(f"사용자가 껐어요. 다른 슬롯의 19.8은 쓸 수 없어요: {e}")
    else:
      log("사용자가 껐어요. 다음 부팅부터 19.8이에요")
      reboot()
      return
  say("다시 켜지면 19.8을 내려받아 설치해요(약 1GB). 인터넷이 필요해요.")
  reboot()


@contextmanager
def taken(lock: Path, refusal: str):
  fd = os.open(lock, os.O_CREAT | os.O_RDONLY, 0o600)
  try:
    end = time.monotonic() + LOCK_WAIT_S
    while True:
      try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
      except BlockingIOError:
        if time.monotonic() >= end:
          raise TrialError(refusal) from None
        time.sleep(1)
    yield
  finally:
    os.close(fd)


def no_git():
  """The updates from the web settings replace these files under this lock, without the updater."""
  return taken(REPO_LOCK, "소프트웨어 업데이트나 오픈파일럿 시작이 진행 중이에요. 끝난 뒤에 다시 해 주세요. " +
                          "시작이 멈춘 상태에서 off를 하려면 SSH에서 off --now를 쓰세요.")


def only_one(command, files=nullcontext):
  LOCK.parent.mkdir(parents=True, exist_ok=True)
  with LOCK.open("a") as f:
    try:
      fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      raise TrialError("다른 곳에서 설치하거나 끄는 중이에요. 끝난 뒤에 다시 해 주세요.") from None
    f.truncate(0)
    f.write(str(os.getpid()))
    f.flush()
    with files():
      return command()


def status() -> None:
  ids = usb_ids()
  net = {p.name for p in Path("/sys/class/net").glob("*")}
  pins = {pin: f"{read(GPIO / f'gpio{pin}/direction') or '없음'}/{read(GPIO / f'gpio{pin}/value') or '-'}" for pin in C3_PINS}
  lines = [f"{name}: {value}" for name, value in (
    ("기기", read(MODEL)), ("AGNOS", read(VERSION)), ("커널", os.uname().release + " " + os.uname().version),
    ("슬롯", sudo("abctl", "--boot_slot").stdout.strip()), ("20.8 시험", load_trial() if TRIAL.exists() else "끔"),
    ("핀", pins), ("판다 USB", sorted(ids & PANDA_IDS)), ("프로세스", health()),
    ("모뎀", sorted(i for i in ids if i[0] in ("2c7c", "05c6"))), ("와이파이", "wlan0" in net), ("GPS 포트", Path("/dev/ttyHS0").exists()),
    ("SSD", Path("/dev/nvme0n1").exists()), ("터치", Path("/dev/input/by-path/platform-894000.i2c-event").exists()),
    ("실패한 서비스", sudo("systemctl", "--failed", "--no-legend", "--plain").stdout.split("\n")[:8]),
    ("부팅 오류", [PRIVATE.sub("(가림)", l)[-150:] for l in sudo("journalctl", "-b", "-u", "boot", "-o", "cat", "--no-pager").stdout.split("\n")
               if "failed" in l or "timed out" in l][:8]),
  )]
  print(PRIVATE.sub("(가림)", "\n".join([*lines, "기록:", *read(LOG).split("\n")[-15:]])))


def main() -> int:
  command = " ".join(sys.argv[1:])
  try:
    if command.startswith("o"):
      require_c3()  # before LOCK, which others wait for
    match command:
      case "boot":
        return boot()
      case "watch":
        watch()
      case "on":
        only_one(on, no_git)
      case "off":
        only_one(off, no_git)
      case "off --now":
        only_one(lambda: off(hung=True))  # a start that hangs holds the lock
      case "status":
        status()
      case _:
        print(__doc__)
        return 2
  except (TrialError, OSError) as e:
    log(str(e))
    return 1
  except Exception as e:  # who started it from the web settings has no terminal to read it in
    traceback.print_exc()
    log(f"예상하지 못한 오류예요: {type(e).__name__}: {e}")
    return 1
  return 0


if __name__ == "__main__":
  sys.exit(main())
