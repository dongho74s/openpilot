import os
import signal
import socket
import subprocess
import threading
import time

import pytest

from openpilot.selfdrive.carrot import obd_control as oc

ADDR = "13:E0:2F:8D:4A:FB"


class FakeParams:
  def __init__(self, **values):
    self.v = {"IsOnroad": False, "ObdPocketLight": False}
    self.v.update(values)

  def get_bool(self, k):
    return bool(self.v.get(k))

  def get(self, k):
    return self.v.get(k)


class FakeLink:
  def __init__(self, rig, address):
    self.rig = rig
    self.address = address
    self.pending = False
    self.closed = False

  def request(self, payload, wait=2.0):
    self.rig.sent.append(payload)
    self.rig.sent_to.append((payload, self.address))
    self.rig.lit_when_sent.append((payload, self.rig.marker()))
    hook = self.rig.on_request.pop(payload, None)
    if hook:
      hook()
    return self.rig.answers.get(payload, "ok")

  def cmd(self, text, wait=2.0):
    self.rig.sent.append(text)
    return ["12.4V"]

  def close(self):
    self.closed = True


class Rig:
  def __init__(self, tmp_path, lit=False, address=ADDR, brand="gm", **params):
    self.params = FakeParams(**params)
    self.lit_path = str(tmp_path / "state" / "pocket_lit")
    self.address_path = str(tmp_path / "state" / "dongle_address")
    if lit:
      oc._write_file(self.lit_path, (ADDR if lit is True else lit) + "\n")
    if address:
      oc._write_file(self.address_path, address + "\n")
    self.t = 100.0
    self.sent = []
    self.answers = {}
    self.on_request = {}
    self.sent_to = []
    self.connects = []
    self.fail_connect = set()
    self.on_connect = None
    self.links = []
    self.lit_when_sent = []
    self.found = [ADDR]
    self.scans = 0
    self.brand_calls = 0
    self.brand_value = brand
    self.ctl = oc.PocketLight(self.params, connect=self._connect, candidates=self._candidates, brand=self._brand,
                              now=lambda: self.t, lit_path=self.lit_path, address_path=self.address_path,
                              status_path=str(tmp_path / "status.json"))

  def _brand(self):
    self.brand_calls += 1
    return self.brand_value

  def _candidates(self):
    self.scans += 1
    return list(self.found)

  def _connect(self, addr):
    self.connects.append(addr)
    if self.on_connect:
      self.on_connect()
    if addr in self.fail_connect or "*" in self.fail_connect:
      raise OSError("Host is down")
    link = FakeLink(self, addr)
    self.links.append(link)
    return link

  @property
  def lit(self):
    return os.path.exists(self.lit_path)

  def marker(self):
    return open(self.lit_path).read().strip() if os.path.isfile(self.lit_path) else None

  def step(self, dt=1.0):
    self.t += dt
    return self.ctl.step()

  def steps(self, n):
    for _ in range(int(n)):
      self.step()


def test_does_nothing_while_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  r.steps(5)
  assert r.ctl.state == "idle" and r.connects == [] and r.sent == []


def test_lights_onroad_and_marks_before_sending(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  st = r.step()
  assert r.connects == [ADDR] and r.sent == [oc.POCKET_ON]
  assert r.lit_when_sent == [(oc.POCKET_ON, ADDR)]   # a crash right after sending still leaves "turn it off" behind
  assert st["state"] == "on" and st["lit"] and st["connected"]


def test_not_a_gm_never_lights(tmp_path):
  r = Rig(tmp_path, brand="hyundai", IsOnroad=True, ObdPocketLight=True)
  r.steps(30)
  assert r.connects == [] and r.sent == []
  assert r.brand_calls == 1   # read once per drive


def test_not_a_gm_still_turns_lamps_off(tmp_path):
  r = Rig(tmp_path, lit=True, brand="hyundai", IsOnroad=True, ObdPocketLight=True)
  r.step()
  assert r.sent == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


def test_keepalive_and_refresh(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.steps(oc.REFRESH_S + 2)
  assert r.sent.count("ATRV") >= int(oc.REFRESH_S // oc.KEEPALIVE_S) - 1
  assert r.sent.count(oc.POCKET_ON) == 2 and len(r.connects) == 1


@pytest.mark.parametrize("change", ["IsOnroad", "ObdPocketLight"])
def test_turns_off_and_frees_the_dongle(tmp_path, change):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v[change] = False
  st = r.step()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit
  assert r.links[-1].closed and not st["connected"] and st["state"] == "idle"
  n = len(r.sent)
  r.steps(30)
  assert len(r.sent) == n and len(r.connects) == 1


def test_start_with_lamps_left_on_turns_them_off(tmp_path):
  r = Rig(tmp_path, lit=True)   # offroad, setting off: a crash or reboot left them lit
  r.step()
  assert r.sent == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


@pytest.mark.parametrize("which,answer", [(oc.POCKET_OFF, "none"), (oc.POCKET_OFF, "refused"), (oc.POCKET_OFF, "bus"),
                                          (oc.END_CONTROL, "none"), (oc.END_CONTROL, "refused"), (oc.END_CONTROL, "busy")])
def test_off_or_end_not_confirmed_keeps_the_marker_and_retries(tmp_path, which, answer):
  r = Rig(tmp_path, lit=True)
  r.answers[which] = answer
  r.step()
  assert r.lit
  r.answers.pop(which)
  r.steps(oc.BUSY_BACKOFF_S + 2)
  assert not r.lit and r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_marker_that_cannot_be_written_blocks_on(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  os.makedirs(r.lit_path)   # a directory where the marker file should go: writing it fails
  r.step()
  assert oc.POCKET_ON not in r.sent and r.ctl.state == "retry"


def test_busy_backs_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.answers[oc.POCKET_ON] = "busy"
  assert r.step()["state"] == "busy" and r.links[-1].closed
  r.steps(oc.BUSY_BACKOFF_S - 2)
  assert len(r.connects) == 1
  r.answers[oc.POCKET_ON] = "ok"
  r.steps(4)
  assert len(r.connects) == 2 and r.ctl.state == "on"


def test_connect_failure_retries_later(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.fail_connect = {"*"}
  r.step()
  r.steps(oc.RETRY_S - 2)
  assert len(r.connects) == 1
  r.fail_connect = set()
  r.steps(3)
  assert r.ctl.state == "on" and len(r.connects) == 2


def test_turned_off_while_connecting_sends_off_not_on(tmp_path):
  r = Rig(tmp_path, lit=True, IsOnroad=True, ObdPocketLight=True)
  r.on_connect = lambda: r.params.v.update(IsOnroad=False, ObdPocketLight=False)
  r.step()
  assert oc.POCKET_ON not in r.sent and r.sent[:2] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_offroad_gives_up_after_the_limit_then_retries_next_drive_with_setting_off(tmp_path):
  r = Rig(tmp_path, lit=True)
  r.fail_connect = {"*"}   # the dongle sleeps with the car off
  r.step()
  r.t += oc.RELEASE_GIVE_UP_S + 1
  assert r.step()["state"] == "gave_up" and r.lit
  n = len(r.connects)
  r.steps(60)
  assert len(r.connects) == n
  r.fail_connect = set()
  r.params.v["IsOnroad"] = True   # next drive, setting still off
  r.steps(oc.RETRY_S + 1)
  assert not r.lit and r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL]


def test_onroad_never_gives_up_releasing(tmp_path):
  r = Rig(tmp_path, lit=True, IsOnroad=True)
  r.fail_connect = {"*"}
  r.t += oc.RELEASE_GIVE_UP_S * 2
  r.steps(oc.RETRY_S + 1)
  assert r.ctl.state != "gave_up" and len(r.connects) >= 2


def test_stop_turns_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.ctl.stop()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit


def test_stop_without_confirmation_keeps_the_marker(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.answers[oc.END_CONTROL] = "none"
  r.ctl.stop()
  assert r.lit


def test_unknown_dongle_is_checked_before_it_is_remembered(tmp_path):
  r = Rig(tmp_path, address=None, IsOnroad=True, ObdPocketLight=True)
  other = "11:22:33:44:55:66"
  r.found = [other, ADDR]
  r.fail_connect = {other}   # first candidate does not answer as an ELM327
  r.step()
  assert r.connects == [other, ADDR]
  assert open(r.address_path).read().strip() == ADDR and r.ctl.state == "on"


def test_no_dongle_scans_at_most_every_ten_minutes(tmp_path):
  r = Rig(tmp_path, address=None, IsOnroad=True, ObdPocketLight=True)
  r.found = []
  r.steps(120)
  assert r.scans == 1 and r.ctl.state == "no_dongle" and not os.path.exists(r.address_path)


def test_stop_signal_cuts_a_scan_short(tmp_path):
  r = Rig(tmp_path, address=None, IsOnroad=True, ObdPocketLight=True)
  r.ctl.candidates = lambda: time.sleep(8) or []   # a Bluetooth scan in progress
  threading.Timer(0.3, os.kill, (os.getpid(), signal.SIGINT)).start()
  start = time.monotonic()
  oc.run(r.ctl, loop_s=0.05)
  assert time.monotonic() - start < 2.0
  assert signal.getsignal(signal.SIGINT) is signal.default_int_handler


class FakeSock:
  def __init__(self, reply):
    self.reply = reply
    self.out = []
    self.pending = b""

  def settimeout(self, t):
    pass

  def sendall(self, data):
    cmd = data.decode().strip()
    self.out.append(cmd)
    self.pending = self.reply(cmd).encode()

  def recv(self, n):
    if not self.pending:
      raise socket.timeout()
    d, self.pending = self.pending, b""
    return d

  def close(self):
    pass


def elm_reply(cmd, answer="EE1B\r\r>", refuse=None):
  if cmd == refuse:
    return "?\r\r>"
  if cmd == "ATZ":
    return "\r\rELM327 v2.3\r\r>"
  if cmd.startswith("AT"):
    return "OK\r\r>"
  return answer


def elm_with(answer):
  return oc.ElmLink(FakeSock(lambda cmd: elm_reply(cmd, answer)))


@pytest.mark.parametrize("answer,status", [
  ("EE1B\r\r>", "ok"),
  ("7F AE 78\rEE 1B\r\r>", "ok"),
  ("7FAE78\r\r>", "busy"),
  ("7F AE 31\r\r>", "refused"),
  ("CAN ERROR\r\r>", "bus"),
  ("NO DATA\r\r>", "none"),
  ("EE\r1B\r\r>", "none"),             # split over two lines is not a confirmation
  ("EE1B\r7F AE 31\r\r>", "refused"),
  ("EE1B\r41 0C 1A F8\r\r>", "none"),  # anything else in the answer
])
def test_request_answers(answer, status):
  assert elm_with(answer).request(oc.POCKET_ON) == status


def test_two_prompts_in_one_read_is_not_trusted():
  with pytest.raises(OSError):
    elm_with("EE1B\r>\r7F AE 31\r\r>").request(oc.POCKET_OFF)


def test_end_control_confirmation():
  assert elm_with("EE00\r\r>").request(oc.END_CONTROL) == "ok"
  assert elm_with("EE1B\r\r>").request(oc.END_CONTROL) == "none"


@pytest.mark.parametrize("refuse", ["ATZ", "ATSP6", "ATSH241", "ATCRA641", "ATCAF1"])
def test_link_setup_must_be_accepted(refuse):
  with pytest.raises(OSError):
    oc.ElmLink(FakeSock(lambda cmd: elm_reply(cmd, refuse=refuse)))


def test_link_sets_up_the_bcm_and_sends_nothing_else():
  sock = FakeSock(elm_reply)
  link = oc.ElmLink(sock)
  assert sock.out[0] == "ATZ" and "ATSH241" in sock.out and "ATCRA641" in sock.out
  assert all(c.startswith("AT") for c in sock.out)
  for bad in ("AE15FFFFFFFFFF", "AE1BFFFFFFFF", "AE02F0F0000000", "AE210000FFFF", "ATSH7E0", "3E00", "14FFFFFF", "ATMA",
              "ae1bffffffffff", "AE1BFFFFFFFFFF\rAE15FF"):
    with pytest.raises(ValueError):
      link.cmd(bad)


def test_candidates_take_the_classic_side_of_the_checked_family():
  out = ("Device D2:E0:2F:8D:4A:FB IOS-Vlink\nDevice 99:88:77:66:55:44 OBDII\nDevice 13:E0:2F:8D:4A:FB Android-Vlink\n"
         "Device 11:22:33:44:55:66 Galaxy\n")

  def run(cmd, **kw):
    return subprocess.CompletedProcess(cmd, 0, stdout=out if cmd[1] == "devices" else "")
  assert oc.dongle_candidates(run=run) == ["13:E0:2F:8D:4A:FB"]


def test_candidates_scan_once_when_unknown():
  seen = []

  def run(cmd, **kw):
    seen.append(cmd[1])
    known = "Device 13:E0:2F:8D:4A:FB Android-Vlink\n" if "--timeout" in seen else ""
    return subprocess.CompletedProcess(cmd, 0, stdout=known if cmd[1] == "devices" else "")
  assert oc.dongle_candidates(run=run, scan_s=1) == ["13:E0:2F:8D:4A:FB"]
  assert seen == ["devices", "--timeout", "devices"]


def test_manager_runs_it_only_for_a_gm_or_while_lamps_are_lit(tmp_path, monkeypatch):
  from types import SimpleNamespace
  pytest.importorskip("openpilot.common.params_pyx")   # native Params: runs on the device
  from openpilot.system.manager import process_config as pc
  lit = tmp_path / "pocket_lit"
  monkeypatch.setattr(oc, "LIT_PATH", str(lit))
  gm, hyundai = SimpleNamespace(brand="gm"), SimpleNamespace(brand="hyundai")
  on, off = FakeParams(ObdPocketLight=True), FakeParams(ObdPocketLight=False)
  assert pc.obd_control(True, on, gm)
  assert not pc.obd_control(False, on, gm)
  assert not pc.obd_control(True, on, hyundai)
  assert not pc.obd_control(True, off, gm)
  assert not pc.obd_control(True, on, None)
  lit.write_text("1\n")
  assert pc.obd_control(False, off, hyundai)


def test_stop_signal_during_the_brand_read_is_not_swallowed(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.ctl.brand = lambda: time.sleep(8) or "gm"
  threading.Timer(0.3, os.kill, (os.getpid(), signal.SIGINT)).start()
  start = time.monotonic()
  oc.run(r.ctl, loop_s=0.05)
  assert time.monotonic() - start < 2.0


def test_interrupted_link_is_not_trusted_for_the_lamp_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.links[-1].pending = True   # stopped while waiting for an answer
  n = len(r.sent)
  r.ctl.stop()
  assert len(r.sent) == n and r.lit and r.links[-1].closed


def test_elm_refuses_new_commands_after_an_interrupted_one():
  link = elm_with("EE1B\r\r>")
  link.pending = True
  with pytest.raises(OSError):
    link.request(oc.POCKET_OFF)


def test_marker_names_the_dongle_and_only_that_one_turns_lamps_off(tmp_path):
  other = "11:22:33:44:55:66"
  r = Rig(tmp_path, lit=other, address=ADDR)   # lit through another dongle; a different one is saved
  r.step()
  assert r.connects == [other] and set(a for _, a in r.sent_to) == {other} and not r.lit


def test_marker_without_a_dongle_never_releases_through_a_guess(tmp_path):
  r = Rig(tmp_path, address=None)
  oc._write_file(r.lit_path, "1\n")   # unreadable address
  r.ctl = oc.PocketLight(r.params, connect=r._connect, candidates=r._candidates, brand=r._brand, now=lambda: r.t,
                         lit_path=r.lit_path, address_path=r.address_path, status_path=str(tmp_path / "s.json"))
  r.steps(60)
  assert r.connects == [] and r.scans == 0 and r.lit


def test_late_carparams_still_lights_this_drive(tmp_path):
  r = Rig(tmp_path, brand="", IsOnroad=True, ObdPocketLight=True)
  r.steps(5)
  assert r.sent == []
  r.brand_value = "gm"
  r.step()
  assert r.sent == [oc.POCKET_ON]


def test_release_retries_are_spaced(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v["ObdPocketLight"] = False
  r.answers[oc.END_CONTROL] = "refused"
  r.steps(3600)
  assert r.sent.count(oc.POCKET_OFF) <= 3600 / oc.RETRY_S + 2 and r.lit


def test_turning_off_goes_out_at_once_even_right_after_on(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v["ObdPocketLight"] = False
  r.step()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.lit
