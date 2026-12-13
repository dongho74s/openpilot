#!/usr/bin/env python3
"""Traverse body outputs over the Bluetooth OBD dongle: keep the door-pocket and storage lamps at full brightness onroad.

The Traverse BCM (diagnostic id 0x241, answers on 0x641) takes GMLAN DeviceControl ($AE) without security access, through
the iCarPro (Vgate ELM327 v2.3) dongle in the OBD port. CPID 1B with FF in all five control bytes lights the door-pocket and
storage lamps at full brightness (found 2026-12-13, see docs/user/ko/settings.md "OBD 제어").

An output the BCM is told to drive stays latched: it does not time out when the tester goes quiet (checked in the car on
2026-12-13). So this process turns the lamps off itself (OFF, then end of device control, both confirmed by the BCM) when the
car goes offroad, when the setting is turned off, and on its own start when a crash or reboot left them lit and they should
not be. LIT_PATH marks "lit and not yet confirmed off": it is written (and read back) before the first ON goes out and removed
only after both confirmations. It is a plain file, not a Param, so a settings backup restore cannot clear it.

The dongle takes one classic Bluetooth (RFCOMM) client at a time, so the link is held only while there is something to do.
Only the three requests below can be sent, and only to the BCM.
"""
import json
import os
import re
import signal
import socket
import subprocess
import time

from openpilot.common.swaglog import cloudlog

BCM_TX, BCM_RX = 0x241, 0x641
RFCOMM_CHANNEL = 1
POCKET_ON = "AE1BFFFFFFFFFF"
POCKET_OFF = "AE1B0000000000"
END_CONTROL = "AE00"   # GMLAN: device control ends, the BCM drives its outputs itself again
REQUESTS = (POCKET_ON, POCKET_OFF, END_CONTROL)
# Adapter settings only; none of them puts a frame on the bus. ATRV reads the supply voltage (keeps the link busy).
INIT = ("ATE0", "ATL0", "ATS0", "ATH0", "ATSP6", "ATCAF1", "ATST19", "ATAT1", f"ATSH{BCM_TX:03X}", f"ATCRA{BCM_RX:03X}")
AT_COMMANDS = ("ATZ", *INIT, "ATRV")
BUS_ERRORS = ("CANERROR", "BUSERROR", "BUSBUSY", "RXERROR", "DATAERROR", "FBERROR", "BUFFERFULL", "STOPPED", "?")
BUSY = "7FAE78"
DONGLE_NAME = re.compile(r"v-?link|icar", re.I)   # the iCarPro / Vgate family this was checked with
ADDRESS = re.compile(r"^[0-9A-F]{2}(:[0-9A-F]{2}){5}$")

LOOP_S = 1.0
KEEPALIVE_S = 10.0          # the RFCOMM link to this dongle idled out after 40-80 s on the Mac
REFRESH_S = 60.0            # resend ON while it should be lit, in case the BCM took the output back
RETRY_S = 15.0              # next connect attempt after a failure (the dongle may be held by another tool)
BUSY_BACKOFF_S = 30.0       # the BCM answered 7F AE 78 (busy) only: leave it alone for a while
RELEASE_GIVE_UP_S = 600.0   # offroad, keep trying to turn the lamps off this long (the dongle sleeps once the car is off)
SCAN_EVERY_S = 600.0        # dongle address unknown: look for it at most this often
STATE_DIR = "/data/obd_control"
LIT_PATH = STATE_DIR + "/pocket_lit"
ADDRESS_PATH = STATE_DIR + "/dongle_address"
STATUS_PATH = "/dev/shm/obd-control.json"


class Stop(Exception):
  """Raised from the SIGINT/SIGTERM handler so a Bluetooth scan or connect in progress is cut short (manager waits 5 s)."""


class ElmLink:
  """One RFCOMM connection to an ELM327 dongle, set up to talk to the BCM. Raises OSError when the dongle does not agree."""

  def __init__(self, sock):
    self.s = sock
    self.s.settimeout(0.05)
    reset = self.cmd("ATZ", 4.0)
    if not any("ELM" in line.upper() for line in reset):
      raise OSError(f"not an ELM327: {reset}")
    for c in INIT:
      if "OK" not in [line.upper() for line in self.cmd(c)]:
        raise OSError(f"ELM refused {c}")

  def _drain(self):
    self.s.settimeout(0.0)
    try:
      while True:
        try:
          chunk = self.s.recv(4096)
        except (socket.timeout, BlockingIOError):
          return
        if not chunk:
          raise OSError("ELM link closed")
    finally:
      self.s.settimeout(0.05)

  def cmd(self, text, wait=2.0):
    if text not in AT_COMMANDS and text not in REQUESTS:
      raise ValueError(f"refused {text}")
    self._drain()   # a late answer to an earlier command must not be read as this one's
    self.s.sendall((text + "\r").encode())
    buf, end = b"", time.monotonic() + wait
    while not buf.rstrip().endswith(b">"):
      if time.monotonic() >= end:
        raise OSError(f"ELM gave no prompt for {text}")
      try:
        chunk = self.s.recv(4096)
      except socket.timeout:
        continue
      if not chunk:
        raise OSError("ELM link closed")
      buf += chunk
    if buf.count(b">") != 1:   # two answers in one read: cannot tell which belongs to this command
      raise OSError(f"ELM answer for {text} is ambiguous")
    text_out = buf.decode(errors="replace").replace(">", "").replace("\n", "\r")
    return [line.strip() for line in text_out.split("\r") if line.strip()]

  def request(self, payload, wait=2.0):
    """'ok' (the BCM confirmed and said nothing else), 'busy' (only 7F AE 78), 'refused' (another 7F AE), 'bus' (an adapter
    or CAN error) or 'none' (anything else, including no answer)."""
    lines = [line.replace(" ", "").upper() for line in self.cmd(payload, wait)]
    if any(err in line for line in lines for err in BUS_ERRORS):
      return "bus"
    confirm = "EE" + payload[2:4]
    if confirm in lines and all(line in (confirm, BUSY) for line in lines):
      return "ok"
    if lines and all(line == BUSY for line in lines):
      return "busy"
    if any(line.startswith("7FAE") for line in lines):
      return "refused"
    return "none"

  def close(self):
    try:
      self.s.close()
    except OSError:
      pass


def dongle_candidates(run=subprocess.run, scan_s=8):
  """Addresses of nearby dongles of the checked family known to BlueZ, scanning once if none is known yet."""
  def known():
    try:
      out = run(["bluetoothctl", "devices"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
      return []
    found = []
    for line in out.splitlines():
      parts = line.split(" ", 2)   # "Device AA:BB:CC:DD:EE:FF Name"
      if len(parts) == 3 and parts[0] == "Device" and DONGLE_NAME.search(parts[2]) and not parts[2].upper().startswith("IOS"):
        found.append(parts[1].upper())   # IOS-Vlink is the dongle's BLE side; RFCOMM needs the classic one
    return found

  found = known()
  if not found:
    try:
      run(["bluetoothctl", "--timeout", str(scan_s), "scan", "on"], capture_output=True, text=True, timeout=scan_s + 5)
    except (OSError, subprocess.SubprocessError):
      return []
    found = known()
  return found


def rfcomm_connect(address):
  s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
  try:
    s.settimeout(8)
    s.connect((address, RFCOMM_CHANNEL))
    return ElmLink(s)
  except BaseException:
    s.close()
    raise


def car_brand(params):
  from openpilot.cereal import car, messaging
  raw = params.get("CarParams")
  return str(messaging.log_from_bytes(raw, car.CarParams).brand) if raw else ""


def _write_file(path, text):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write(text)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)


class PocketLight:
  def __init__(self, params, connect=rfcomm_connect, candidates=dongle_candidates, brand=None, now=time.monotonic,
               lit_path=LIT_PATH, address_path=ADDRESS_PATH, status_path=STATUS_PATH):
    self.params = params
    self.connect = connect
    self.candidates = candidates
    self.brand = brand or (lambda: car_brand(params))
    self.now = now
    self.lit_path, self.address_path, self.status_path = lit_path, address_path, status_path
    self.link = None
    self.lit = os.path.isfile(lit_path)   # left lit by a crash or a reboot
    self.next_connect = self.next_keepalive = self.next_refresh = self.next_scan = 0.0
    self.busy_until = 0.0
    self.release_deadline = None
    self.is_gm = None   # read once per drive
    self.state = "idle"
    self.error = ""
    self._status = None

  # --- state on disk ---------------------------------------------------------------------------------------------------
  def _mark(self, lit):
    """Record lit/off durably; True only when the file now says so (ON must not go out unless the marker is on disk)."""
    try:
      if lit:
        _write_file(self.lit_path, "1\n")
      elif os.path.lexists(self.lit_path):
        os.remove(self.lit_path)
    except OSError as e:
      cloudlog.error(f"obd_control: marker write failed: {e}")
    ok = os.path.isfile(self.lit_path) == lit
    if ok:
      self.lit = lit
    return ok

  def _saved_address(self):
    try:
      with open(self.address_path) as f:
        addr = f.read().strip().upper()
    except OSError:
      return None
    return addr if ADDRESS.match(addr) else None

  # --- inputs ----------------------------------------------------------------------------------------------------------
  def _want(self):
    """(lamps wanted on, car onroad). Lighting needs a GM; turning lamps off does not."""
    onroad = self.params.get_bool("IsOnroad")
    if not onroad:
      self.is_gm = None
      return False, False
    if not self.params.get_bool("ObdPocketLight"):
      return False, True
    if self.is_gm is None:
      try:
        self.is_gm = self.brand() == "gm"
      except Exception:
        self.is_gm = False
    return self.is_gm, True

  # --- link ------------------------------------------------------------------------------------------------------------
  def _close(self):
    if self.link is not None:
      self.link.close()
      self.link = None

  def _fail(self, t, msg):
    if msg != self.error:
      cloudlog.warning(f"obd_control: {msg}")
    self.error = msg
    self.state = "connecting"
    self._close()
    self.next_connect = t + RETRY_S

  def _open(self, t):
    addr = self._saved_address()
    if addr is not None:
      try:
        self.link = self.connect(addr)
      except (OSError, ValueError) as e:
        self._fail(t, f"connect {addr}: {e}")
      return
    if t < self.next_scan:
      self.state, self.error = "no_dongle", "dongle not found"
      self.next_connect = t + RETRY_S
      return
    self.next_scan = t + SCAN_EVERY_S
    for cand in self.candidates():
      try:
        link = self.connect(cand)   # answers ATZ as an ELM327 and takes the BCM setup, or raises
      except (OSError, ValueError) as e:
        cloudlog.info(f"obd_control: candidate {cand} rejected: {e}")
        continue
      try:
        _write_file(self.address_path, cand + "\n")
      except OSError as e:
        cloudlog.warning(f"obd_control: could not save the dongle address: {e}")
      cloudlog.info(f"obd_control: dongle {cand}")
      self.link = link
      return
    self.state, self.error = "no_dongle", "dongle not found"
    self.next_connect = t + RETRY_S

  # --- main step -------------------------------------------------------------------------------------------------------
  def step(self):
    t = self.now()
    want, onroad = self._want()
    if want or onroad:
      self.release_deadline = None   # onroad the dongle is awake: keep trying for as long as it takes
    elif self.lit and self.release_deadline is None:
      self.release_deadline = t + RELEASE_GIVE_UP_S

    if not (want or self.lit):
      self.state = "idle"
      self._close()
      return self._publish()
    if not want and self.release_deadline is not None and t > self.release_deadline:
      if self.state != "gave_up":
        cloudlog.error("obd_control: could not turn the pocket lamps off; trying again on the next drive or start")
      self.state = "gave_up"
      self._close()
      return self._publish()
    if t < self.busy_until:
      return self._publish()

    if self.link is None:
      if t < self.next_connect:
        return self._publish()
      self._open(t)
      if self.link is None:
        return self._publish()
      self.next_keepalive = t + KEEPALIVE_S
      self.next_refresh = 0.0
      want, _ = self._want()   # connecting can take seconds: decide on the latest state

    try:
      if want:
        if t >= self.next_refresh:
          if not self._mark(True):
            self.state, self.error = "retry", "could not record the lit marker"
            self.next_refresh = t + RETRY_S
          else:
            self._after(t, self.link.request(POCKET_ON), on=True)
      else:
        self._release(t)
      if self.link is not None and t >= self.next_keepalive:
        self.link.cmd("ATRV")
        self.next_keepalive = t + KEEPALIVE_S
    except (OSError, ValueError) as e:
      self._fail(t, str(e))
    return self._publish()

  def _release(self, t, wait=2.0):
    st = self.link.request(POCKET_OFF, wait)
    if st == "ok":
      st = self.link.request(END_CONTROL, wait)
      if st == "ok" and self._mark(False):
        self.state, self.error = "idle", ""
        self.release_deadline = None
        self._close()   # free the dongle for other tools
        return
    self._after(t, st, on=False)

  def _after(self, t, st, on):
    if st == "ok":
      self.state, self.error = ("on" if on else "releasing"), ""
      self.next_refresh = t + REFRESH_S
    elif st == "busy":
      self.state, self.error = "busy", "BCM busy (7F AE 78)"
      self.busy_until = t + BUSY_BACKOFF_S
      self._close()
    else:
      self.state, self.error = "retry", f"BCM answer: {st}"
      self.next_refresh = t + RETRY_S

  def stop(self):
    """On exit: one quick try to turn the lamps off (manager kills 5 s after asking; the BCM answers in about 30 ms).
    If it does not go through, the marker stays, manager keeps the process wanted and the next start tries again."""
    if self.lit and self.link is not None:
      try:
        self._release(self.now(), wait=1.0)
      except (OSError, ValueError):
        pass
    self._close()

  def _publish(self):
    status = {"state": self.state, "lit": self.lit, "connected": self.link is not None, "error": self.error}
    if status != self._status:
      self._status = status
      try:
        tmp = self.status_path + ".tmp"
        with open(tmp, "w") as f:
          json.dump(dict(status, time=time.time()), f)
        os.replace(tmp, self.status_path)
      except OSError:
        pass
    return status


def run(ctl, loop_s=LOOP_S):
  def _stop(*_):
    raise Stop()

  old = {s: signal.signal(s, _stop) for s in (signal.SIGINT, signal.SIGTERM)}   # manager stops processes with SIGINT
  try:
    while True:
      ctl.step()
      time.sleep(loop_s)
  except Stop:
    pass
  finally:
    for s in old:
      signal.signal(s, signal.SIG_IGN)   # a second signal must not cut the lamp-off short
    try:
      ctl.stop()
    finally:
      for s, h in old.items():
        signal.signal(s, h)


def main():
  from openpilot.common.params import Params
  run(PocketLight(Params()))


if __name__ == "__main__":
  main()
