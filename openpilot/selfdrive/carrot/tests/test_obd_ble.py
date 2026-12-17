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
    self.timeout = None

  def settimeout(self, t):
    self.timeout = t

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
  def __init__(self, objects, visible_after=0, resolved=True, acquire_write=True, connected=False, connect_error=None,
               resolved_from_connect=1):
    self.objs, self.visible_after, self.resolved, self.acquire_write = objects, visible_after, resolved, acquire_write
    self.connected, self.connect_error = connected, connect_error
    self.resolved_from_connect = resolved_from_connect   # the Connect call (1st, 2nd, ...) whose discovery completes
    self.timeout_log = []
    self.dongle = Dongle()
    self.calls = []
    self.timeouts = {}
    self.polls = 0
    self.closed = False
    self.write_sock = None

  def call(self, path, interface, method, signature=None, body=(), timeout=ble.CALL_S):
    self.calls.append((path, method, body))
    self.timeouts.setdefault(method, timeout)
    self.timeout_log.append((method, timeout))
    if method == "Connect" and self.connect_error:
      raise OSError(f"BLE Connect: {self.connect_error}")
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
    if name == "Connected":
      return self.connected
    return self.resolved and (self.connected or self.methods().count("Connect") >= self.resolved_from_connect)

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

def c(service, uuid, *flags, path=None, instance=None):
  instance = instance or f"/{service}"
  return (path or f"{instance}/{uuid}", instance, service, uuid, list(flags))


def test_pick_prefers_a_known_serial_service():
  chars = [c("abcd", "abce", "notify"), c("abcd", "abcf", "write"),
           c("fff0", "fff1", "notify"), c("fff0", "fff2", "write-without-response")]
  notify, write = ble.pick(chars)
  assert (notify[3], write[3]) == ("fff1", "fff2")


@pytest.mark.parametrize("chars, want", [
  ([c("ffe0", "ffe1", "read", "notify", "write-without-response")], ("ffe1", "ffe1")),          # HM-10 style, one char
  ([c("18f0", "2af0", "notify"), c("18f0", "2af1", "write")], ("2af0", "2af1")),
  ([c("e7810a71-73ae-499d-8c15-faa9aef0c3f2", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f", "notify", "write")],
   ("bef8d6c9-9c21-4c9e-b632-bd58c1009f9f",) * 2),
  ([c(ble.NUS.format(1), ble.NUS.format(3), "notify"), c(ble.NUS.format(1), ble.NUS.format(2), "write")],
   (ble.NUS.format(3), ble.NUS.format(2))),
  # an unknown vendor service with a notifying and a writable characteristic of its own
  ([c("180a", "2a29", "read"), c("0000abcd-1111", "0000abcd-1112", "notify"), c("0000abcd-1111", "0000abcd-1113", "write")],
   ("0000abcd-1112", "0000abcd-1113")),
  ([c("ffa0", "ffa1", "notify", "write-without-response")], ("ffa1", "ffa1")),
])
def test_pick_finds_the_serial_pair(chars, want):
  notify, write = ble.pick(chars)
  assert (notify[3], write[3]) == want


def test_pick_keeps_a_pair_inside_one_service_instance():
  first, second = "/dev/service000c", "/dev/service0020"
  chars = [c("fff0", "fff1", "notify", instance=first),
           c("fff0", "fff1", "notify", instance=second), c("fff0", "fff2", "write", instance=second)]
  notify, write = ble.pick(chars)
  assert notify[1] == write[1] == second


@pytest.mark.parametrize("chars", [
  [],
  [c("1800", "2a00", "read"), c("180f", "2a19", "read", "notify")],                     # standard services only
  [c("fff0", "fff1", "indicate"), c("fff0", "fff2", "write")],                           # indicate only: no AcquireNotify
  [c("fff0", "fff1", "notify"), c("fff1", "fff2", "write")],                             # notify and write in two services
  [c("180d", "2a37", "notify"), c("180d", "2a39", "write")],                             # heart rate: SIG, never written
  [c("fe59", "8ec90003-f315-4f60-9fb8-838830daea50", "indicate", "write")],              # Nordic DFU
  [c("00001530-1212-efde-1523-785feabcd123", "00001531-1212-efde-1523-785feabcd123", "notify", "write")],   # legacy DFU
  [c("0000abcd-1111", "2a37", "notify"), c("0000abcd-1111", "2a39", "write")],           # SIG characteristics
  [c("fffd", "f1d0fff1-deb0-4c49-8a8e-de4b5f8dfc40", "notify"),
   c("fffd", "f1d0fff2-deb0-4c49-8a8e-de4b5f8dfc40", "write")],                         # FIDO U2F (SDO, not vendor)
  [c("fff6", "18ee2ef5-263d-4559-959f-4f9c429f9d12", "notify"),
   c("fff6", "18ee2ef5-263d-4559-959f-4f9c429f9d11", "write")],                         # Matter (SDO)
  [c("fff0", "abcd0001-0000-1000-8000-00805f9b34fb", "notify"),
   c("fff0", "abcd0002-0000-1000-8000-00805f9b34fb", "write")],                         # FFF0 beyond its known pair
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
  clock = Clock()
  with pytest.raises(OSError, match="not resolved"):
    connect(bus, clock)
  # one fresh connection and discovery more, then it gives up and hangs up
  assert bus.methods().count("Connect") == 2 and bus.methods()[-1] == "Disconnect" and bus.closed
  assert [t for m, t in bus.timeout_log if m == "Connect"] == [ble.CONNECT_S, ble.RECONNECT_S]
  assert clock.t <= 2 * ble.RESOLVE_S + 1


def test_a_stalled_first_discovery_connects_once_more():
  # IOS-Vlink, 2026-12-16: its answer to the characteristic discovery was lost in a connection update, and BlueZ would
  # have waited out its 30 s ATT timeout; the second connection resolved at once
  bus = Bus(chars_fff0(), resolved_from_connect=2)
  link = connect(bus)
  assert bus.methods()[:4] == ["Connect", "Disconnect", "Connect", "AcquireNotify"]
  assert link.cmd("ATRV") == ["OK"]
  link.close()
  assert bus.methods()[-1] == "Disconnect"


def test_someone_elses_connection_is_not_dropped_to_rediscover():
  bus = Bus(chars_fff0(), connected=True, resolved=False)
  with pytest.raises(OSError, match="not resolved"):
    connect(bus)
  assert "Connect" not in bus.methods() and "Disconnect" not in bus.methods()


class LiveBus(Bus):
  """Connected follows our Connect and Disconnect; the link stays up `linger` polls after a Disconnect (BlueZ's 2 s
  disconnect timer), and `replies` gives each Connect call's outcome in turn (None: it connects)."""

  def __init__(self, *args, linger=0, replies=(), **kwargs):
    super().__init__(*args, **kwargs)
    self.linger, self.replies, self.up = linger, list(replies), False

  def call(self, path, interface, method, signature=None, body=(), timeout=ble.CALL_S):
    if method == "Connect":
      reply = self.replies.pop(0) if self.replies else None
      if isinstance(reply, BaseException):
        self.calls.append((path, method, body))
        self.timeout_log.append((method, timeout))
        raise reply
      self.up = True
    elif method == "Disconnect":
      self.left = self.linger
    return super().call(path, interface, method, signature, body, timeout)

  def prop(self, path, interface, name):
    if name == "Connected":
      if self.up and self.methods() and self.methods()[-1] == "Disconnect":
        if self.left <= 0:
          self.up = False
        self.left -= 1
      return self.up
    return super().prop(path, interface, name)


def test_the_reconnect_waits_for_the_stalled_link_to_go_down():
  bus = LiveBus(chars_fff0(), resolved_from_connect=2, linger=5)
  connect(bus).close()
  assert bus.methods()[:4] == ["Connect", "Disconnect", "Connect", "AcquireNotify"]


def test_a_stalled_link_that_will_not_go_down_is_not_connected_onto():
  # Connect on a link BlueZ still holds returns at once without a new discovery: give up instead, and hang up
  bus = LiveBus(chars_fff0(), resolved_from_connect=2, linger=10 ** 6)
  with pytest.raises(OSError, match="not resolved"):
    connect(bus)
  assert bus.methods().count("Connect") == 1 and bus.methods()[-1] == "Disconnect"


@pytest.mark.parametrize("error", ["org.bluez.Error.InProgress", "org.bluez.Error.AlreadyConnected"])
def test_someone_else_connecting_in_between_keeps_their_connection(error):
  bus = LiveBus(chars_fff0(), resolved=False, replies=[None, OSError(f"BLE Connect: {error}")])
  with pytest.raises(OSError):
    connect(bus)
  assert bus.methods() == ["Connect", "Disconnect", "Connect"]


def test_an_interrupted_connect_is_cancelled():
  # SIGINT (manager stopping obd_control) while BlueZ works on our Connect: it must not stay pending for the dongle
  bus = LiveBus(chars_fff0(), replies=[KeyboardInterrupt()])
  with pytest.raises(KeyboardInterrupt):
    connect(bus)
  assert bus.methods() == ["Connect", "Disconnect"] and bus.closed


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


def test_writes_are_bounded():
  bus = Bus(chars_fff0(write_flags=("write",)))
  link = connect(bus)
  assert bus.timeouts["WriteValue"] == ble.WRITE_S
  link.close()
  bus = Bus(chars_fff0())
  link = connect(bus)
  assert bus.write_sock.timeout == ble.WRITE_S
  link.close()
  assert bus.timeouts["Disconnect"] == ble.DISCONNECT_S


def test_an_already_connected_dongle_is_used_and_left_connected():
  bus = Bus(chars_fff0(), connected=True)
  link = connect(bus)
  assert "Connect" not in bus.methods()
  link.close()
  assert "Disconnect" not in bus.methods() and bus.closed


def test_a_failure_on_someone_elses_connection_does_not_disconnect_it():
  objs = {k: v for k, v in chars_fff0().items() if "service000c" not in k}
  bus = Bus(objs, connected=True)
  with pytest.raises(OSError, match="no serial"):
    connect(bus)
  assert "Disconnect" not in bus.methods()


@pytest.mark.parametrize("error, disconnects", [
  ("org.bluez.Error.InProgress", False),     # another program is connecting it
  ("no answer from BlueZ", True),            # our own Connect may still be running: cancel it
  ("org.bluez.Error.Failed", True),
])
def test_a_failed_connect(error, disconnects):
  bus = Bus(chars_fff0(), connect_error=error)
  with pytest.raises(OSError):
    connect(bus)
  assert ("Disconnect" in bus.methods()) == disconnects and bus.closed


def test_already_connected_reported_by_connect_goes_on_without_owning_it():
  bus = Bus(chars_fff0(), connect_error="org.bluez.Error.AlreadyConnected")
  link = connect(bus)
  link.close()
  assert "Disconnect" not in bus.methods()


def test_a_slow_write_counts_against_the_answer_wait():
  class SlowSock:
    def __init__(self):
      self.answer = b""

    def settimeout(self, t):
      pass

    def sendall(self, data):
      import time
      time.sleep(0.3)
      self.answer = b"OK\r\r>" if not data.startswith(b"ATZ") else b"ELM327 v2.3\r\r>"

    def recv(self, n):
      d, self.answer = self.answer, b""
      if not d:
        raise TimeoutError()
      return d

    def close(self):
      pass
  link = oc.ElmLink(SlowSock())
  with pytest.raises(OSError, match="no prompt"):
    link.cmd("ATRV", 0.2)


def test_saved_transport_keeps_the_replaced_dongle(tmp_path):
  path = str(tmp_path / "dongle_address")
  old = "13:E0:2F:8D:4A:FB"
  (tmp_path / "dongle_address.json").write_text(json.dumps(
    {"address": ADDR, "name": "IOS-Vlink", "transport": "classic", "transports": {old: "ble", ADDR: "classic"}}))
  assert oc.saved_transport(path, old) == "ble"
  assert oc.saved_transport(path, ADDR) == "classic"
  assert oc.saved_transport(path, "66:1E:11:00:16:97") == "classic"


@pytest.mark.parametrize("first, second", [("classic", "ble"), ("ble", "classic")])
@pytest.mark.parametrize("left, tried", [(-1, False), (+1, True)])
def test_probe_tries_the_other_transport_only_with_time_for_it(monkeypatch, first, second, left, tried):
  # a BLE retry that ran 25 s still leaves time for a quick RFCOMM check; a slow RFCOMM failure leaves none for BLE
  order = []

  def fail(kind):
    def connect(address):
      order.append(kind)
      raise OSError(kind)
    return connect
  monkeypatch.setattr(oc, "rfcomm_connect", fail("classic"))
  monkeypatch.setattr(oc, "ble_connect", fail("ble"))
  with pytest.raises(OSError):
    oc.probe(ADDR, first, deadline=100.0, clock=lambda: 100.0 - oc.PROBE_SECOND_MIN_S[second] - left)
  assert order == ([first, second] if tried else [first])


def test_a_long_failed_connect_still_waits_retry_s(tmp_path):
  clock = Clock()
  clock.t = 100.0

  def slow_fail(addr):
    clock.t += 20.0
    raise OSError("BLE dongle not found nearby")
  path = tmp_path / "dongle_address"
  path.write_text(ADDR + "\n")
  ctl = oc.ObdControl(params=None, connect=slow_fail, model=lambda: "", now=clock.now, address_path=str(path),
                      status_path=str(tmp_path / "s.json"), lit_path=str(tmp_path / "lit"), turn_path=str(tmp_path / "turn"),
                      beam_path=str(tmp_path / "beam"), show_path=str(tmp_path / "show"),
                      rev_blink_path=str(tmp_path / "rb"), hb_lamp_path=str(tmp_path / "hb"))
  ctl._open(100.0)
  assert ctl.link is None and ctl.next_connect == pytest.approx(120.0 + oc.RETRY_S)
