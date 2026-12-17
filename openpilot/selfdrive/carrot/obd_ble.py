"""BLE (GATT) link to an ELM327 OBD dongle, for obd_control (2026-12-16).

A BLE ELM327 dongle has no serial port profile: it carries the same AT and OBD text over a GATT characteristic it
notifies its answers on and one it takes commands on (often one service such as FFF0 with FFF1 notify and FFF2 write,
or FFE0 with one FFE1 for both). This connects to one through BlueZ over D-Bus (jeepney, as carrot/bluetooth does) and
asks BlueZ for the notify characteristic as a socket (AcquireNotify: one datagram per notification) and, where the
characteristic writes without response, the write one too (AcquireWrite; else WriteValue calls). GattSerial makes the
pair look like the RFCOMM socket ElmLink reads and writes (settimeout, recv, sendall, fileno for poll, close), so the
ELM327 check, the BCM requests and the hang-up watch are the same code: BlueZ closes the notify socket when the link
drops, which reads as a closed link.

A dongle BlueZ has no D-Bus object for (none since bluetoothd started, or an unconnected one dropped after 30 s) is
found first by an LE discovery of up to DISCOVER_S. Closing disconnects the dongle so a phone app can take it, but only
a connection this link made itself: one that was already up (another program's, or one a killed controller left) is
used and left as it was, and a Connect BlueZ reports as already in progress (someone else's) is not cancelled.

A dongle can drop its answer to a GATT discovery request sent while the connection parameters change (the IOS-Vlink
did on its first connection, 2026-12-16), and BlueZ then waits out its 30 s ATT timeout: when the services have not
resolved after RESOLVE_S on a connection this link made, it disconnects, waits for the link to go down (a Connect on a
link BlueZ still holds returns at once with no new discovery) and connects once more; whoever took the dongle in
between keeps it. Connecting and discovery take 30 s at most in all, inside the registration's 38 s.

Every BlueZ call is bounded, a write by WRITE_S, so one command never holds the controller much past its answer wait
(manager allows 5 s between SIGINT and SIGKILL, and the lamps are handed back in that time). Only a known serial
profile or a vendor-specific service is written to: never a Bluetooth SIG service such as a heart-rate control point.
A dual-mode dongle that shows one address for both classic and BLE may get a classic connection from Device1.Connect
(BlueZ 5.72 picks the bearer itself); dongles seen so far use two addresses (vLink: 13:E0:... classic, D2:E0:... BLE).
"""
import socket
import time

from jeepney import DBusAddress, new_method_call
from jeepney.wrappers import DBusErrorResponse, unwrap_msg

BLUEZ = "org.bluez"
ADAPTER_PATH = "/org/bluez/hci0"
ADAPTER = "org.bluez.Adapter1"
DEVICE = "org.bluez.Device1"
SERVICE = "org.bluez.GattService1"
CHAR = "org.bluez.GattCharacteristic1"
OBJECTS = "org.freedesktop.DBus.ObjectManager"
PROPS = "org.freedesktop.DBus.Properties"

DISCOVER_S = 6.0    # LE discovery for a dongle BlueZ has no object for yet (it advertises every 0.1-1 s)
CONNECT_S = 10.0    # LE connect
RESOLVE_S = 5.0     # GATT discovery after it (1-4 s when the dongle answers every request)
RECONNECT_S = 5.0   # the one connect again after a discovery that stalled
POLL_S = 0.2
CALL_S = 5.0        # any other BlueZ call
WRITE_S = 1.0       # one GATT write (WriteValue, or the AcquireWrite socket)
DISCONNECT_S = 2.0
CHUNK = 20          # the default ATT MTU (23) less its header: an ELM command line is under 20 bytes anyway

SIG_BASE = "-0000-1000-8000-00805f9b34fb"
NUS = "6e40000{}-b5a3-f393-e0a9-e50e24dcca9e"   # Nordic UART service
# (service, notify, write) of the serial services ELM327 BLE dongles are known to use, tried in this order.
KNOWN = (
  ("fff0", "fff1", "fff2"),
  ("ffe0", "ffe1", "ffe1"),
  ("18f0", "2af0", "2af1"),
  ("e7810a71-73ae-499d-8c15-faa9aef0c3f2", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f"),
  (NUS.format(1), NUS.format(3), NUS.format(2)),
)
# Vendor-specific services that are firmware update ports, never a serial link.
NOT_SERIAL = {"00001530-1212-efde-1523-785feabcd123", "8e400001-f315-4f60-9fb8-838830daea50"}


def short_uuid(uuid):
  uuid = str(uuid).lower()
  if uuid.startswith("0000") and uuid.endswith(SIG_BASE):
    return uuid[4:8]
  return uuid


# 16-bit UUIDs assigned to standards bodies (Wi-Fi Direct FFEF; FFF1-FFFE: digital keys, FiRa, Matter, Zigbee Direct,
# FIDO2, Remote ID, Thread, AirFuel, FIDO U2F...): not serial. FFF0 is one too (PKOC) but cheap serial modules have
# used it for years: only its known fff1/fff2 pair (KNOWN) is taken, never the vendor fallback.
SDO_16 = frozenset({0xFFEF, *range(0xFFF0, 0xFFFF)})


def _vendor(uuid):
  """Not a Bluetooth SIG assigned number: a 128-bit UUID of its own, or a 16-bit one in FF00-FFFC (unassigned, what
  cheap serial modules use). SIG services, characteristics and member or SDO services (2Axx, 18xx, FExx, FFEF,
  FFF0-FFFE) are not."""
  if len(uuid) != 4:
    return uuid not in NOT_SERIAL
  try:
    n = int(uuid, 16)
  except ValueError:
    return False
  return n >= 0xFF00 and n not in SDO_16


def device_path(address, adapter=ADAPTER_PATH):
  return f"{adapter}/dev_{address.upper().replace(':', '_')}"


def _value(props, key, default=None):
  item = props.get(key)
  return item[1] if isinstance(item, tuple) and len(item) == 2 else default


def characteristics(objects, dev_path):
  """[(path, service path, service uuid, uuid, flags)] of the device's GATT characteristics."""
  services = {path: short_uuid(_value(ifaces[SERVICE], "UUID", "")) for path, ifaces in objects.items()
              if path.startswith(dev_path + "/") and SERVICE in ifaces}
  out = []
  for path, ifaces in sorted(objects.items()):
    if not path.startswith(dev_path + "/") or CHAR not in ifaces:
      continue
    props = ifaces[CHAR]
    service_path = str(_value(props, "Service", ""))
    out.append((path, service_path, services.get(service_path, ""), short_uuid(_value(props, "UUID", "")),
                [str(f) for f in _value(props, "Flags", [])]))
  return out


def _notifies(flags):
  return "notify" in flags   # AcquireNotify needs notify; an indicate-only characteristic is not supported here


def _writes(flags):
  return "write-without-response" in flags or "write" in flags


def pick(chars):
  """(notify char, write char) of one service instance: a known serial profile first (in KNOWN order), else the first
  vendor-specific service with a vendor-specific notifying and writable characteristic. Raises OSError when there is
  none."""
  instances = {}
  for c in chars:
    instances.setdefault(c[1], []).append(c)
  for service, notify_uuid, write_uuid in KNOWN:
    for members in instances.values():
      if members[0][2] != service:
        continue
      notify = next((c for c in members if c[3] == notify_uuid and _notifies(c[4])), None)
      write = next((c for c in members if c[3] == write_uuid and _writes(c[4])), None)
      if notify and write:
        return notify, write
  for members in instances.values():
    if not _vendor(members[0][2]):
      continue
    notify = next((c for c in members if _vendor(c[3]) and _notifies(c[4])), None)
    write = next((c for c in members if _vendor(c[3]) and _writes(c[4])), None)
    if notify and write:
      return notify, write
  raise OSError("no serial GATT characteristics (notify and write)")


class Bus:
  """Blocking D-Bus calls to BlueZ; every error reply becomes an OSError."""

  def __init__(self, conn):
    self.conn = conn

  def call(self, path, interface, method, signature=None, body=(), timeout=CALL_S):
    msg = new_method_call(DBusAddress(path, bus_name=BLUEZ, interface=interface), method, signature, body)
    try:
      return unwrap_msg(self.conn.send_and_get_reply(msg, timeout=timeout))
    except DBusErrorResponse as e:
      raise OSError(f"BLE {method}: {e.name}") from None
    except TimeoutError:
      raise OSError(f"BLE {method}: no answer from BlueZ") from None

  def objects(self):
    return self.call("/", OBJECTS, "GetManagedObjects")[0]

  def prop(self, path, interface, name):
    return self.call(path, PROPS, "Get", "ss", (interface, name))[0][1]

  def close(self):
    try:
      self.conn.close()
    except Exception:
      pass


def open_bus():
  from jeepney.io.blocking import open_dbus_connection
  return Bus(open_dbus_connection(bus="SYSTEM", enable_fds=True))


class GattSerial:
  """The notify and write characteristics as the socket ElmLink expects. settimeout is the read timeout; a write has
  its own WRITE_S, and one that times out breaks the link (ElmLink sees an error mid-command and is not reused)."""

  def __init__(self, bus, dev_path, notify_sock, write_sock, write_path, write_type, owned=True):
    self.bus, self.dev_path, self.owned = bus, dev_path, owned
    self.n, self.w = notify_sock, write_sock
    self.write_path, self.write_type = write_path, write_type
    self.closed = False
    if self.w is not None:
      self.w.settimeout(WRITE_S)

  def settimeout(self, t):
    self.n.settimeout(t)

  def fileno(self):
    return self.n.fileno()

  def recv(self, size):
    return self.n.recv(size)

  def sendall(self, data):
    for i in range(0, len(data), CHUNK):
      chunk = bytes(data[i:i + CHUNK])
      if self.w is not None:
        try:
          sent = self.w.send(chunk)
        except TimeoutError:
          raise OSError("BLE write timed out") from None
        if sent != len(chunk):
          raise OSError("BLE write cut short")
      else:
        self.bus.call(self.write_path, CHAR, "WriteValue", "aya{sv}", (chunk, {"type": ("s", self.write_type)}),
                      timeout=WRITE_S)

  def close(self):
    if self.closed:
      return
    self.closed = True
    for s in (self.n, self.w):
      if s is not None:
        try:
          s.close()
        except OSError:
          pass
    if self.owned:
      _disconnect(self.bus, self.dev_path)
    self.bus.close()


def _disconnect(bus, dev_path):
  try:
    bus.call(dev_path, DEVICE, "Disconnect", timeout=DISCONNECT_S)
  except Exception:
    pass


def _discover(bus, dev_path, clock, sleep):
  """An LE discovery until BlueZ has an object for the dongle (raises OSError after DISCOVER_S)."""
  bus.call(ADAPTER_PATH, ADAPTER, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},))
  bus.call(ADAPTER_PATH, ADAPTER, "StartDiscovery")
  try:
    end = clock() + DISCOVER_S
    while clock() < end:
      if dev_path in bus.objects():
        return
      sleep(POLL_S * 2.5)
    raise OSError("BLE dongle not found nearby")
  finally:
    try:
      bus.call(ADAPTER_PATH, ADAPTER, "StopDiscovery")
    except Exception:
      pass


def _connect(bus, dev_path, timeout):
  """Device1.Connect. True when the connection is this link's to drop, False when it was already up (someone else's).
  A failure raises OSError with `owned`: False when another program's Connect is in progress (left alone), else True
  (our own Connect may still be running in BlueZ, so the caller cancels it)."""
  try:
    bus.call(dev_path, DEVICE, "Connect", timeout=timeout)
    return True
  except OSError as e:
    if "AlreadyConnected" in str(e):
      return False
    e.owned = "InProgress" not in str(e)
    raise


def _disconnected(bus, dev_path, clock, sleep):
  """True once BlueZ reports the link down (its own disconnect timer is 2 s), False after DISCONNECT_S + 1 s."""
  end = clock() + DISCONNECT_S + 1.0
  while bus.prop(dev_path, DEVICE, "Connected"):
    if clock() >= end:
      return False
    sleep(POLL_S)
  return True


def _resolved(bus, dev_path, clock, sleep):
  """True once BlueZ has the dongle's GATT services, False after RESOLVE_S."""
  end = clock() + RESOLVE_S
  while not bus.prop(dev_path, DEVICE, "ServicesResolved"):
    if clock() >= end:
      return False
    sleep(POLL_S)
  return True


def _fd_socket(fd):
  """A socket from an fd BlueZ passed (jeepney FileDescriptor)."""
  return fd.to_socket() if hasattr(fd, "to_socket") else socket.socket(fileno=int(fd))


def gatt_serial(address, bus_factory=open_bus, clock=time.monotonic, sleep=time.sleep):
  """Connect to the BLE dongle at address and return its GattSerial (raises OSError)."""
  bus = bus_factory()
  dev_path = device_path(address)
  owned = False
  notify_sock = write_sock = None
  try:
    if dev_path not in bus.objects():
      _discover(bus, dev_path, clock, sleep)
    if not bus.prop(dev_path, DEVICE, "Connected"):
      owned = True   # a Connect cut short before its reply (SIGINT) may still be running in BlueZ: cancel it too
      owned = _connect(bus, dev_path, CONNECT_S)
    if not _resolved(bus, dev_path, clock, sleep):
      if not owned:
        raise OSError("BLE services not resolved")   # not ours to drop and connect again
      _disconnect(bus, dev_path)
      if not _disconnected(bus, dev_path, clock, sleep):
        raise OSError("BLE services not resolved")   # still our stalled connection: dropped again below
      owned = True
      owned = _connect(bus, dev_path, RECONNECT_S)   # whoever connected it in between keeps it (not owned)
      if not _resolved(bus, dev_path, clock, sleep):
        raise OSError("BLE services not resolved")
    notify, write = pick(characteristics(bus.objects(), dev_path))
    fd, _mtu = bus.call(notify[0], CHAR, "AcquireNotify", "a{sv}", ({},))
    notify_sock = _fd_socket(fd)
    write_type = "command" if "write-without-response" in write[4] else "request"
    if write_type == "command":
      try:
        fd, _mtu = bus.call(write[0], CHAR, "AcquireWrite", "a{sv}", ({},))
        write_sock = _fd_socket(fd)
      except OSError:
        write_sock = None   # WriteValue calls instead
    return GattSerial(bus, dev_path, notify_sock, write_sock, write[0], write_type, owned)
  except BaseException as e:
    owned = getattr(e, "owned", owned)
    for s in (notify_sock, write_sock):
      if s is not None:
        try:
          s.close()
        except OSError:
          pass
    if owned:
      _disconnect(bus, dev_path)
    bus.close()
    raise
