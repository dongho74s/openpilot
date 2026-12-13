#!/usr/bin/env python3
"""Traverse body outputs over the Bluetooth OBD dongle: keep the door-pocket and storage lamps at full brightness onroad.

The Traverse BCM (diagnostic id 0x241, answers on 0x641) takes GMLAN DeviceControl ($AE) without security access, through
the iCarPro (Vgate ELM327 v2.3) dongle in the OBD port. CPID 1B with FF in all five control bytes lights the door-pocket and
storage lamps at full brightness (found 2026-12-13, see docs/user/ko/settings.md "OBD 제어").

An output the BCM is told to drive stays latched: it does not time out when the tester goes quiet (checked in the car on
2026-12-13). So this process turns the lamps off itself when the car goes offroad, when the setting is turned off and on its
own start (a crash or reboot may have left them on: ObdPocketLightLit is set before the first ON is sent and cleared only
after the BCM confirms the OFF). The dongle takes one classic Bluetooth (RFCOMM) client at a time, so the link is held only
while there is something to do and other tools can use the dongle otherwise.

Only the three requests below are ever sent, and only to the BCM.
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
AT_COMMANDS = ("ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATSP6", "ATCAF1", "ATST19", "ATAT1", f"ATSH{BCM_TX:03X}",
               f"ATCRA{BCM_RX:03X}", "ATRV")
INIT = AT_COMMANDS[1:-1]
BUS_ERRORS = ("CAN ERROR", "BUS ERROR", "BUS BUSY", "RX ERROR", "DATA ERROR", "FB ERROR")
DONGLE_NAME = re.compile(r"vlink|obd|elm327|icar", re.I)
ADDRESS = re.compile(r"^[0-9A-F]{2}(:[0-9A-F]{2}){5}$")

LOOP_S = 1.0
KEEPALIVE_S = 10.0          # the RFCOMM link to this dongle idled out after 40-80 s on the Mac
REFRESH_S = 60.0            # resend ON while it should be lit, in case the BCM took the output back
RETRY_S = 15.0              # next connect attempt after a failure (the dongle may be held by another tool)
BUSY_BACKOFF_S = 30.0       # the BCM kept answering 7F AE 78 (busy): leave it alone for a while
RELEASE_GIVE_UP_S = 600.0   # keep trying to turn the lamps off this long after they should go off
SCAN_EVERY_S = 600.0        # dongle address unknown: look for it at most this often
STATUS_PATH = "/dev/shm/obd-control.json"


class ElmLink:
  """One RFCOMM connection to the ELM327 dongle, set up to talk to the BCM."""

  def __init__(self, sock):
    self.s = sock
    self.s.settimeout(0.05)
    self.cmd("ATZ", 4.0)
    for c in INIT:
      self.cmd(c)

  def _drain(self):
    got = b""
    self.s.settimeout(0.0)
    try:
      while True:
        try:
          chunk = self.s.recv(4096)
        except (socket.timeout, BlockingIOError):
          return got
        if not chunk:
          raise OSError("ELM link closed")
        got += chunk
    finally:
      self.s.settimeout(0.05)

  def cmd(self, text, wait=2.0):
    if text not in AT_COMMANDS and text not in REQUESTS:
      raise ValueError(f"refused {text}")
    self._drain()   # a late answer to an earlier request must not be read as this one's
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
    return [l.strip() for l in buf.decode(errors="replace").replace(">", "").split("\r") if l.strip()]

  def request(self, payload, wait=2.0):
    """'ok' (the BCM confirmed), 'busy' (only 7F AE 78), 'refused' (another 7F), 'bus' (CAN error) or 'none'."""
    lines = self.cmd(payload, wait)
    text = "".join(lines).replace(" ", "").upper()
    if any(w.replace(" ", "") in text for w in BUS_ERRORS):
      return "bus"
    if "EE" + payload[2:4] in text:   # 7F AE 78 (response pending) may come first, then EE <cpid>
      return "ok"
    if "7FAE78" in text:
      return "busy"
    if "7FAE" in text:
      return "refused"
    return "none"

  def close(self):
    try:
      self.s.close()
    except OSError:
      pass


def find_dongle(run=subprocess.run, scan_s=8):
  """Address of a nearby ELM-style OBD dongle known to BlueZ, scanning once if none is known yet. None if not found."""
  def known():
    try:
      out = run(["bluetoothctl", "devices"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
      return None
    for line in out.splitlines():
      parts = line.split(" ", 2)   # "Device AA:BB:CC:DD:EE:FF Name"
      if len(parts) == 3 and parts[0] == "Device" and DONGLE_NAME.search(parts[2]) and not parts[2].upper().startswith("IOS"):
        return parts[1].upper()   # IOS-Vlink is the dongle's BLE side; RFCOMM needs the classic one
    return None

  found = known()
  if found is None:
    try:
      run(["bluetoothctl", "--timeout", str(scan_s), "scan", "on"], capture_output=True, text=True, timeout=scan_s + 5)
    except (OSError, subprocess.SubprocessError):
      return None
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


class PocketLight:
  def __init__(self, params, connect=rfcomm_connect, find=find_dongle, now=time.monotonic, status_path=STATUS_PATH):
    self.params = params
    self.connect = connect
    self.find = find
    self.now = now
    self.status_path = status_path
    self.link = None
    self.lit = params.get_bool("ObdPocketLightLit")   # left on by a crash or a reboot: turn it off first
    self.next_connect = self.next_keepalive = self.next_refresh = self.next_scan = 0.0
    self.busy_until = 0.0
    self.release_deadline = None
    self.state = "idle"
    self.error = ""
    self._status = None

  def _mark(self, lit):
    if lit != self.lit or self.params.get_bool("ObdPocketLightLit") != lit:
      self.params.put_bool("ObdPocketLightLit", lit)
    self.lit = lit

  def _address(self, t):
    addr = (self.params.get("ObdDongleAddress") or b"")
    addr = (addr.decode() if isinstance(addr, bytes) else str(addr)).strip().upper()
    if ADDRESS.match(addr):
      return addr
    if t < self.next_scan:
      return None
    self.next_scan = t + SCAN_EVERY_S
    found = self.find()
    if found and ADDRESS.match(found):
      self.params.put("ObdDongleAddress", found)
      cloudlog.info(f"obd_control: dongle {found}")
      return found
    return None

  def _close(self):
    if self.link is not None:
      self.link.close()
      self.link = None

  def _fail(self, t, msg):
    if msg != self.error:
      cloudlog.warning(f"obd_control: {msg}")
    self.error = msg
    self._close()
    self.next_connect = t + RETRY_S

  def step(self):
    t = self.now()
    onroad = self.params.get_bool("IsOnroad")
    want = onroad and self.params.get_bool("ObdPocketLight")
    if want:
      self.release_deadline = None
    elif self.lit and self.release_deadline is None:
      self.release_deadline = t + RELEASE_GIVE_UP_S

    gave_up = not want and self.release_deadline is not None and t > self.release_deadline
    if not (want or self.lit) or gave_up:
      if gave_up and self.state != "gave_up":
        cloudlog.error("obd_control: could not turn the pocket lamps off; will try again on the next start or drive")
      self.state = "gave_up" if gave_up else "idle"
      self._close()
      return self._publish()

    if t < self.busy_until:
      return self._publish()

    if self.link is None:
      if t < self.next_connect:
        return self._publish()
      addr = self._address(t)
      if addr is None:
        self.state, self.error = "no_dongle", "dongle not found"
        self.next_connect = t + RETRY_S
        return self._publish()
      try:
        self.link = self.connect(addr)
      except (OSError, ValueError) as e:
        self._fail(t, f"connect {addr}: {e}")
        self.state = "connecting"
        return self._publish()
      self.next_keepalive = t + KEEPALIVE_S
      self.next_refresh = 0.0

    try:
      if want:
        if t >= self.next_refresh:
          self._mark(True)   # before sending, so a crash right after still leaves "turn it off" behind
          st = self.link.request(POCKET_ON)
          self._after(t, st, on=True)
      else:
        st = self.link.request(POCKET_OFF)
        if st == "ok":
          self.link.request(END_CONTROL)
          self._mark(False)
          self.state, self.error = "idle", ""
          self.release_deadline = None
          self._close()   # free the dongle for other tools
          return self._publish()
        self._after(t, st, on=False)
      if self.link is not None and t >= self.next_keepalive:
        self.link.cmd("ATRV")
        self.next_keepalive = t + KEEPALIVE_S
    except (OSError, ValueError) as e:
      self._fail(t, str(e))
      self.state = "connecting"
    return self._publish()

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
    """On exit: try once to turn the lamps off; the marker stays set if that fails, for the next start.
    Quick, because manager kills the process 5 s after asking it to stop (the BCM answers in about 30 ms)."""
    if self.lit and self.link is not None:
      try:
        if self.link.request(POCKET_OFF, wait=1.5) == "ok":
          self.link.request(END_CONTROL, wait=1.0)
          self._mark(False)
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


def main():
  from openpilot.common.params import Params
  ctl = PocketLight(Params())
  running = [True]

  def _stop(*_):
    running[0] = False

  signal.signal(signal.SIGTERM, _stop)
  signal.signal(signal.SIGINT, _stop)   # manager stops processes with SIGINT
  try:
    while running[0]:
      ctl.step()
      end = time.monotonic() + LOOP_S
      while running[0] and time.monotonic() < end:
        time.sleep(0.1)
  finally:
    ctl.stop()


if __name__ == "__main__":
  main()
