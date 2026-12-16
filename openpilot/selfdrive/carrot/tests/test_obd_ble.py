"""BLE (GATT) ELM327 link: characteristic choice, the BlueZ call sequence, and ElmLink running over it."""
import json
import socket

import pytest

from openpilot.selfdrive.carrot import obd_ble as ble
from openpilot.selfdrive.carrot import obd_control as oc

ADDR = "D2:E0:2F:8D:4A:FB"
DEV = ble.device_path(ADDR)
SIG = "0000{}-0000-1000-8000-00805f9b34fb"


def reply(cmd):
  if cmd == "ATZ":
    return "\r\rELM327 v2.3\r\r>"
  if cmd.startswith("AT"):
    return "OK\r\r>"
  if cmd.startswith("AE"):
    return "EE" + cmd[2:4] + "\r\r>"
  return "NO DATA\r\r>"


class Dongle:
  """Takes command bytes as GATT writes and answers through the notify socket in 20-byte notifications."""

  def __init__(self):
    self.notify_mine, self.notify_peer = socket.socketpair()
    self.buf = b""
    self.writes = []

  def write(self, chunk):
    self.writes.append(bytes(chunk))
    self.buf += bytes(chunk)
    while b"\r" in self.buf:
      line, self.buf = self.buf.split(b"\r", 1)
      out = reply(line.decode()).encode()
      for i in range(0, len(out), 20):
        self.notify_peer.sendall(out[i:i + 20])


class WriteSock:
  def __init__(self, dongle):
    self.dongle = dongle
    self.closed = False

  def send(self, data):
    self.dongle.write(data)
    return len(data)

  def close(self):
    self.closed = True


class FD:
  def __init__(self, sock):
    self.sock = sock

  def to_socket(self):
    return self.sock


def chars_fff0(write_flags=("write-without-response", "write")):
  return {
    DEV: {ble.DEVICE: {"Name": ("s", "IOS-Vlink")}},
    DEV + "/service0001": {ble.SERVICE: {"UUID": ("s", SIG.format("1800"))}},
    DEV + "/service0001/char0002": {ble.CHAR: {"UUID": ("s", SIG.format("2a00")), "Service": ("o", DEV + "/service0001"),
                                               "Flags": ("as", ["read"])}},
    DEV + "/service000c": {ble.SERVICE: {"UUID": ("s", SIG.format("fff0"))}},
    DEV + "/service000c/char000d": {ble.CHAR: {"UUID": ("s", SIG.format("fff1")), "Service": ("o", DEV + "/service000c"),
                                               "Flags": ("as", ["notify"])}},
    DEV + "/service000c/char0010": {ble.CHAR: {"UUID": ("s", SIG.format("fff2")), "Service": ("o", DEV + "/service000c"),
                                               "Flags": ("as", list(write_flags))}},
  }


class Bus:
  def __init__(self, objects, visible_after=0, resolved=True, acquire_write=True):
    self.objs, self.visible_after, self.resolved, self.acquire_write = objects, visible_after, resolved, acquire_write
    self.dongle = Dongle()
    self.calls = []
    self.polls = 0
    self.closed = False
    self.write_sock = None

  def call(self, path, interface, method, signature=None, body=(), timeout=ble.CALL_S):
    self.calls.append((path, method, body))
    if method == "AcquireNotify":
      return (FD(self.dongle.notify_mine), 23)
    if method == "AcquireWrite":
      if not self.acquire_write:
        raise OSError("BLE AcquireWrite: org.bluez.Error.NotSupported")
      self.write_sock = WriteSock(self.dongle)
      return (FD(self.write_sock), 23)
    if method == "WriteValue":
      self.dongle.write(body[0])
    return ()

  def objects(self):
    self.polls += 1
    return self.objs if self.polls > self.visible_after else {}

  def prop(self, path, interface, name):
    return self.resolved

  def close(self):
    self.closed = True

  def methods(self):
    return [c[1] for c in self.calls]


class Clock:
  def __init__(self):
    self.t = 0.0

  def now(self):
    return self.t

  def sleep(self, dt):
    self.t += dt


def connect(bus, clock=None):
  clock = clock or Clock()
  return oc.ElmLink(ble.gatt_serial(ADDR, bus_factory=lambda: bus, clock=clock.now, sleep=clock.sleep), ADDR)


# --- characteristic choice ------------------------------------------------------------------------------------------

def c(service, uuid, *flags, path=None):
  return (path or f"/{service}/{uuid}", service, uuid, list(flags))


def test_pick_prefers_a_known_serial_service():
  chars = [c("abcd", "abce", "notify"), c("abcd", "abcf", "write"),
           c("fff0", "fff1", "notify"), c("fff0", "fff2", "write-without-response")]
  notify, write = ble.pick(chars)
  assert (notify[2], write[2]) == ("fff1", "fff2")


@pytest.mark.parametrize("chars, want", [
  ([c("ffe0", "ffe1", "read", "notify", "write-without-response")], ("ffe1", "ffe1")),          # HM-10 style, one char
  ([c("18f0", "2af0", "notify"), c("18f0", "2af1", "write")], ("2af0", "2af1")),
  ([c("e7810a71-73ae-499d-8c15-faa9aef0c3f2", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f", "notify", "write")],
   ("bef8d6c9-9c21-4c9e-b632-bd58c1009f9f",) * 2),
  # an unknown vendor service with a notifying and a writable characteristic
  ([c("180a", "2a29", "read"), c("0000abcd-1111", "x1", "notify"), c("0000abcd-1111", "x2", "write")], ("x1", "x2")),
])
def test_pick_finds_the_serial_pair(chars, want):
  notify, write = ble.pick(chars)
  assert (notify[2], write[2]) == want


@pytest.mark.parametrize("chars", [
  [],
  [c("1800", "2a00", "read"), c("180f", "2a19", "read", "notify")],                     # standard services only
  [c("fff0", "fff1", "indicate"), c("fff0", "fff2", "write")],                           # indicate only: no AcquireNotify
  [c("fff0", "fff1", "notify"), c("fff1", "fff2", "write")],                             # notify and write in two services
])
def test_pick_refuses_without_a_serial_pair(chars):
  with pytest.raises(OSError):
    ble.pick(chars)


def test_short_uuid():
  assert ble.short_uuid(SIG.format("FFF1")) == "fff1"
  assert ble.short_uuid("E7810A71-73AE-499D-8C15-FAA9AEF0C3F2") == "e7810a71-73ae-499d-8c15-faa9aef0c3f2"


# --- the BlueZ sequence and ElmLink over it --------------------------------------------------------------------------

def test_elm327_over_ble_talks_like_rfcomm():
  bus = Bus(chars_fff0())
  link = connect(bus)
  assert bus.methods()[:3] == ["Connect", "AcquireNotify", "AcquireWrite"]
  assert "StartDiscovery" not in bus.methods()                     # BlueZ already knew it
  assert link.request("AE1BFFFFFFFFFF") == "ok"                    # the answer arrives in 20-byte notifications
  assert all(len(w) <= ble.CHUNK for w in bus.dongle.writes)
  assert link.connected()
  link.close()
  assert bus.methods()[-1] == "Disconnect" and bus.closed and bus.write_sock.closed


def test_write_with_response_goes_through_write_value():
  bus = Bus(chars_fff0(write_flags=("write",)))
  link = connect(bus)
  assert "AcquireWrite" not in bus.methods()
  writes = [b for p, m, b in bus.calls if m == "WriteValue"]
  assert writes and all(b[1] == {"type": ("s", "request")} and len(b[0]) <= ble.CHUNK for b in writes)
  assert link.request("AE1B0000000000") == "ok"
  link.close()


def test_a_refused_acquire_write_falls_back_to_write_value():
  bus = Bus(chars_fff0(), acquire_write=False)
  link = connect(bus)
  writes = [b for p, m, b in bus.calls if m == "WriteValue"]
  assert writes and all(b[1] == {"type": ("s", "command")} for b in writes)
  link.close()


def test_an_unknown_dongle_is_found_by_an_le_discovery_first():
  bus = Bus(chars_fff0(), visible_after=3)
  link = connect(bus)
  m = bus.methods()
  assert m[:2] == ["SetDiscoveryFilter", "StartDiscovery"]
  assert bus.calls[0][2] == ({"Transport": ("s", "le")},)
  assert m.index("StopDiscovery") < m.index("Connect")
  link.close()


def test_a_dongle_not_found_stops_discovery_and_never_connects():
  bus = Bus(chars_fff0(), visible_after=10**9)
  with pytest.raises(OSError, match="not found"):
    connect(bus)
  assert "StopDiscovery" in bus.methods() and "Connect" not in bus.methods() and bus.closed


def test_services_that_never_resolve_give_up_and_disconnect():
  bus = Bus(chars_fff0(), resolved=False)
  with pytest.raises(OSError, match="not resolved"):
    connect(bus)
  assert bus.methods()[-1] == "Disconnect" and bus.closed


def test_no_serial_characteristics_disconnects():
  objs = {k: v for k, v in chars_fff0().items() if "service000c" not in k}
  bus = Bus(objs)
  with pytest.raises(OSError, match="no serial"):
    connect(bus)
  assert bus.methods()[-1] == "Disconnect" and bus.closed


def test_ble_connect_closes_on_a_failed_elm_check(monkeypatch):
  bus = Bus(chars_fff0())
  bus.dongle.write = lambda chunk: bus.dongle.notify_peer.sendall(b"?\r\r>") if chunk.endswith(b"\r") else None
  monkeypatch.setattr(ble, "open_bus", lambda: bus)
  monkeypatch.setattr(ble.gatt_serial, "__defaults__", (lambda: bus, Clock().now, Clock().sleep))
  with pytest.raises(OSError):
    oc.ble_connect(ADDR)
  assert bus.closed and bus.methods()[-1] == "Disconnect"


def test_a_dropped_ble_link_reads_as_closed():
  bus = Bus(chars_fff0())
  link = connect(bus)
  bus.dongle.notify_peer.close()                                     # BlueZ closes the notify socket on a disconnect
  assert not link.connected()
  with pytest.raises(OSError):
    link.request("AE1BFFFFFFFFFF")
  link.close()


# --- which transport obd_control uses ------------------------------------------------------------------------------

def test_saved_transport(tmp_path):
  path = str(tmp_path / "dongle_address")
  assert oc.saved_transport(path, ADDR) == "classic"               # no meta: a registration from before BLE
  (tmp_path / "dongle_address.json").write_text(json.dumps({"address": ADDR, "name": "IOS-Vlink", "transport": "ble"}))
  assert oc.saved_transport(path, ADDR) == "ble"
  assert oc.saved_transport(path, "13:E0:2F:8D:4A:FB") == "classic"   # an address the meta does not name
  (tmp_path / "dongle_address.json").write_text("not json")
  assert oc.saved_transport(path, ADDR) == "classic"


def test_the_controller_connects_the_way_the_dongle_was_registered(tmp_path, monkeypatch):
  used = []
  monkeypatch.setattr(oc, "rfcomm_connect", lambda a: used.append(("classic", a)))
  monkeypatch.setattr(oc, "ble_connect", lambda a: used.append(("ble", a)))
  path = str(tmp_path / "dongle_address")
  ctl = oc.ObdControl(params=None, model=lambda: "", address_path=path, status_path=str(tmp_path / "s.json"),
                      lit_path=str(tmp_path / "lit"), turn_path=str(tmp_path / "turn"), beam_path=str(tmp_path / "beam"),
                      show_path=str(tmp_path / "show"), rev_blink_path=str(tmp_path / "rb"), hb_lamp_path=str(tmp_path / "hb"))
  ctl.connect(ADDR)
  (tmp_path / "dongle_address.json").write_text(json.dumps({"address": ADDR, "transport": "ble"}))
  ctl.connect(ADDR)
  assert used == [("classic", ADDR), ("ble", ADDR)]


class Link:
  def close(self):
    pass


@pytest.mark.parametrize("first, works, tried, got", [
  ("classic", {"classic"}, ["classic"], "classic"),
  ("classic", {"ble"}, ["classic", "ble"], "ble"),
  ("ble", {"ble"}, ["ble"], "ble"),
  ("ble", {"classic"}, ["ble", "classic"], "classic"),
])
def test_probe_tries_the_expected_transport_first(monkeypatch, first, works, tried, got):
  order = []

  def make(kind):
    def connect(address):
      order.append(kind)
      if kind not in works:
        raise OSError(f"{kind} failed")
      return Link()
    return connect
  monkeypatch.setattr(oc, "rfcomm_connect", make("classic"))
  monkeypatch.setattr(oc, "ble_connect", make("ble"))
  assert oc.probe(ADDR, first) == got and order == tried


def test_probe_raises_when_neither_answers(monkeypatch):
  monkeypatch.setattr(oc, "rfcomm_connect", lambda a: (_ for _ in ()).throw(OSError("classic")))
  monkeypatch.setattr(oc, "ble_connect", lambda a: (_ for _ in ()).throw(OSError("ble")))
  with pytest.raises(OSError, match="ble"):
    oc.probe(ADDR)
