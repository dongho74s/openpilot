import socket
import subprocess

import pytest

from openpilot.selfdrive.carrot import obd_control as oc


class FakeParams:
  def __init__(self, **values):
    self.v = {"IsOnroad": False, "ObdPocketLight": False, "ObdPocketLightLit": False, "ObdDongleAddress": ""}
    self.v.update(values)
    self.writes = []

  def get_bool(self, k):
    return bool(self.v.get(k))

  def get(self, k):
    return self.v.get(k)

  def put_bool(self, k, val):
    self.writes.append((k, val))
    self.v[k] = bool(val)

  def put(self, k, val):
    self.writes.append((k, val))
    self.v[k] = val


class FakeLink:
  def __init__(self, log, answers):
    self.log = log
    self.answers = answers
    self.closed = False

  def request(self, payload, wait=2.0):
    self.log.append(payload)
    return self.answers.get(payload, "ok")

  def cmd(self, text, wait=2.0):
    self.log.append(text)
    return ["12.4V"]

  def close(self):
    self.closed = True


class Rig:
  ADDR = "13:E0:2F:8D:4A:FB"

  def __init__(self, tmp_path, **params):
    params.setdefault("ObdDongleAddress", self.ADDR)
    self.params = FakeParams(**params)
    self.t = 100.0
    self.sent = []
    self.answers = {}
    self.connects = []
    self.fail_connect = False
    self.links = []
    self.lit_when_sent = []
    self.ctl = oc.PocketLight(self.params, connect=self._connect, find=lambda: None, now=lambda: self.t,
                              status_path=str(tmp_path / "status.json"))

  def _connect(self, addr):
    self.connects.append(addr)
    if self.fail_connect:
      raise OSError("Host is down")
    link = FakeLink(self.sent, self.answers)
    orig = link.request

    def request(payload, wait=2.0):
      self.lit_when_sent.append((payload, self.params.v["ObdPocketLightLit"]))
      return orig(payload, wait)
    link.request = request
    self.links.append(link)
    return link

  def step(self, dt=1.0):
    self.t += dt
    return self.ctl.step()


def test_does_nothing_while_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True)
  for _ in range(5):
    assert r.step()["state"] == "idle"
  assert r.connects == [] and r.sent == []


def test_lights_onroad_and_marks_before_sending(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  st = r.step()
  assert r.connects == [Rig.ADDR]
  assert r.sent == [oc.POCKET_ON]
  assert r.lit_when_sent == [(oc.POCKET_ON, True)]   # a crash right after sending still leaves "turn it off" behind
  assert st["state"] == "on" and st["lit"] and st["connected"]


def test_keepalive_and_refresh(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  for _ in range(int(oc.REFRESH_S) + 1):
    r.step()
  assert r.sent.count("ATRV") >= int(oc.REFRESH_S // oc.KEEPALIVE_S) - 1
  assert r.sent.count(oc.POCKET_ON) == 2
  assert len(r.connects) == 1


@pytest.mark.parametrize("change", ["offroad", "setting_off"])
def test_turns_off_and_frees_the_dongle(tmp_path, change):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.params.v["IsOnroad" if change == "offroad" else "ObdPocketLight"] = False
  st = r.step()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL]
  assert not r.params.v["ObdPocketLightLit"]
  assert r.links[-1].closed and not st["connected"] and st["state"] == "idle"
  n = len(r.sent)
  for _ in range(30):
    r.step()
  assert len(r.sent) == n and len(r.connects) == 1


def test_start_with_lamps_left_on_turns_them_off(tmp_path):
  r = Rig(tmp_path, ObdPocketLightLit=True)   # offroad, setting off: a crash or reboot left them lit
  r.step()
  assert r.sent == [oc.POCKET_OFF, oc.END_CONTROL]
  assert not r.params.v["ObdPocketLightLit"]


def test_off_not_confirmed_keeps_the_marker_and_retries(tmp_path):
  r = Rig(tmp_path, ObdPocketLightLit=True)
  r.answers[oc.POCKET_OFF] = "none"
  r.step()
  assert r.params.v["ObdPocketLightLit"] and oc.END_CONTROL not in r.sent
  r.answers[oc.POCKET_OFF] = "ok"
  for _ in range(int(oc.RETRY_S) + 1):
    r.step()
  assert not r.params.v["ObdPocketLightLit"]


def test_busy_backs_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.answers[oc.POCKET_ON] = "busy"
  assert r.step()["state"] == "busy"
  assert r.links[-1].closed
  for _ in range(int(oc.BUSY_BACKOFF_S) - 2):
    r.step()
  assert len(r.connects) == 1
  r.answers[oc.POCKET_ON] = "ok"
  for _ in range(4):
    r.step()
  assert len(r.connects) == 2 and r.ctl.state == "on"


def test_connect_failure_retries_later(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.fail_connect = True
  r.step()
  for _ in range(int(oc.RETRY_S) - 2):
    r.step()
  assert len(r.connects) == 1
  r.fail_connect = False
  for _ in range(3):
    r.step()
  assert r.ctl.state == "on" and len(r.connects) == 2


def test_gives_up_releasing_after_the_limit_then_tries_again_next_drive(tmp_path):
  r = Rig(tmp_path, ObdPocketLightLit=True)
  r.fail_connect = True
  r.step()
  r.t += oc.RELEASE_GIVE_UP_S + 1
  st = r.step()
  assert st["state"] == "gave_up" and r.params.v["ObdPocketLightLit"]
  n = len(r.connects)
  for _ in range(60):
    r.step()
  assert len(r.connects) == n
  r.fail_connect = False
  r.params.v.update(IsOnroad=True, ObdPocketLight=True)
  for _ in range(int(oc.RETRY_S) + 1):
    r.step()
  assert r.ctl.state == "on"


def test_stop_turns_off(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True)
  r.step()
  r.ctl.stop()
  assert r.sent[-2:] == [oc.POCKET_OFF, oc.END_CONTROL] and not r.params.v["ObdPocketLightLit"]


def test_unknown_dongle_is_found_once_and_remembered(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True, ObdDongleAddress="")
  calls = []

  def find():
    calls.append(1)
    return "13:e0:2f:8d:4a:fb".upper()
  r.ctl.find = find
  r.step()
  assert calls == [1] and r.params.v["ObdDongleAddress"] == Rig.ADDR and r.connects == [Rig.ADDR]


def test_no_dongle_scans_at_most_every_ten_minutes(tmp_path):
  r = Rig(tmp_path, IsOnroad=True, ObdPocketLight=True, ObdDongleAddress="")
  calls = []
  r.ctl.find = lambda: calls.append(1)
  for _ in range(120):
    r.step()
  assert len(calls) == 1 and r.ctl.state == "no_dongle"


class FakeSock:
  def __init__(self, reply):
    self.reply = reply
    self.out = []
    self.pending = b""

  def settimeout(self, t):
    pass

  def sendall(self, data):
    self.out.append(data.decode().strip())
    cmd = data.decode().strip()
    self.pending = (self.reply(cmd) + "\r\r>").encode()

  def recv(self, n):
    if not self.pending:
      raise socket.timeout()
    d, self.pending = self.pending, b""
    return d

  def close(self):
    pass


def elm_with(answer):
  return oc.ElmLink(FakeSock(lambda cmd: answer if cmd.startswith("AE") else "OK"))


@pytest.mark.parametrize("answer,status", [
  ("EE1B", "ok"),
  ("7F AE 78\rEE 1B", "ok"),
  ("7FAE78", "busy"),
  ("7F AE 31", "refused"),
  ("CAN ERROR", "bus"),
  ("NO DATA", "none"),
])
def test_request_answers(answer, status):
  assert elm_with(answer).request(oc.POCKET_ON) == status


def test_link_sets_up_the_bcm_and_sends_nothing_else():
  sock = FakeSock(lambda cmd: "OK")
  link = oc.ElmLink(sock)
  assert sock.out[0] == "ATZ" and "ATSH241" in sock.out and "ATCRA641" in sock.out
  assert all(c.startswith("AT") for c in sock.out)
  for bad in ("AE15FFFFFFFFFF", "AE1BFFFFFFFF", "AE02F0F0000000", "ATSH7E0", "3E00", "14FFFFFF", "ATMA"):
    with pytest.raises(ValueError):
      link.cmd(bad)


def test_find_dongle_takes_the_classic_side():
  out = "Device D2:E0:2F:8D:4A:FB IOS-Vlink\nDevice 13:E0:2F:8D:4A:FB Android-Vlink\nDevice 11:22:33:44:55:66 Galaxy\n"

  def run(cmd, **kw):
    return subprocess.CompletedProcess(cmd, 0, stdout=out if cmd[1] == "devices" else "")
  assert oc.find_dongle(run=run) == "13:E0:2F:8D:4A:FB"


def test_find_dongle_scans_once_when_unknown():
  seen = []

  def run(cmd, **kw):
    seen.append(cmd[1])
    known = "Device 13:E0:2F:8D:4A:FB Android-Vlink\n" if "--timeout" in seen else ""
    return subprocess.CompletedProcess(cmd, 0, stdout=known if cmd[1] == "devices" else "")
  assert oc.find_dongle(run=run, scan_s=1) == "13:E0:2F:8D:4A:FB"
  assert seen == ["devices", "--timeout", "devices"]
