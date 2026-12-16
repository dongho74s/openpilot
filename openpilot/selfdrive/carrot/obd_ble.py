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
found first by an LE discovery of up to DISCOVER_S. Closing disconnects the dongle so a phone app can take it.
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

DISCOVER_S = 6.0    # LE discovery for a dongle BlueZ has no object for yet (it advertises every 0.1–1 s)
CONNECT_S = 10.0    # LE connect, then again for GATT discovery: a failed probe of both transports stays inside the web's 45 s
POLL_S = 0.2
CALL_S = 10.0
CHUNK = 20          # the default ATT MTU (23) less its header: an ELM command line is under 20 bytes anyway

SIG_BASE = "-0000-1000-8000-00805f9b34fb"
# (service, notify, write) of the serial services ELM327 BLE dongles are known to use, tried in this order.
KNOWN = (
  ("fff0", "fff1", "fff2"),
  ("ffe0", "ffe1", "ffe1"),
  ("18f0", "2af0", "2af1"),
  ("e7810a71-73ae-499d-8c15-faa9aef0c3f2", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f", "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f"),
)
# Bluetooth SIG services that are never the serial one (GAP, GATT, device information, battery, ...).
STANDARD = {"1800", "1801", "1805", "180a", "180f", "1812", "fe59"}


def short_uuid(uuid):
  uuid = str(uuid).lower()
  if uuid.startswith("0000") and uuid.endswith(SIG_BASE):
    return uuid[4:8]
  return uuid


def device_path(address, adapter=ADAPTER_PATH):
  return f"{adapter}/dev_{address.upper().replace(':', '_')}"


def _value(props, key, default=None):
  item = props.get(key)
  return item[1] if isinstance(item, tuple) and len(item) == 2 else default


def characteristics(objects, dev_path):
  """[(path, service uuid, uuid, flags)] of the device's GATT characteristics."""
  services = {path: short_uuid(_value(ifaces[SERVICE], "UUID", "")) for path, ifaces in objects.items()
              if path.startswith(dev_path + "/") and SERVICE in ifaces}
  out = []
  for path, ifaces in sorted(objects.items()):
    if not path.startswith(dev_path + "/") or CHAR not in ifaces:
      continue
    props = ifaces[CHAR]
    service = services.get(_value(props, "Service", ""), "")
    out.append((path, service, short_uuid(_value(props, "UUID", "")), [str(f) for f in _value(props, "Flags", [])]))
  return out


def _notifies(flags):
  return "notify" in flags   # AcquireNotify needs notify; an indicate-only characteristic is not supported here


def _writes(flags):
  return "write-without-response" in flags or "write" in flags


def pick(chars):
  """(notify char, write char) for the serial link: a known service first, else the first other service with a
  notifying and a writable characteristic. Raises OSError when there is none."""
  for service, notify_uuid, write_uuid in KNOWN:
    notify = next((c for c in chars if c[1] == service and c[2] == notify_uuid and _notifies(c[3])), None)
    write = next((c for c in chars if c[1] == service and c[2] == write_uuid and _writes(c[3])), None)
    if notify and write:
      return notify, write
  for service in dict.fromkeys(c[1] for c in chars):
    if service in STANDARD:
      continue
    notify = next((c for c in chars if c[1] == service and _notifies(c[3])), None)
    write = next((c for c in chars if c[1] == service and _writes(c[3])), None)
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
  """The notify and write characteristics as the socket ElmLink expects."""

  def __init__(self, bus, dev_path, notify_sock, write_sock, write_path, write_type):
    self.bus, self.dev_path = bus, dev_path
    self.n, self.w = notify_sock, write_sock
    self.write_path, self.write_type = write_path, write_type
    self.closed = False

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
        if self.w.send(chunk) != len(chunk):
          raise OSError("BLE write cut short")
      else:
        self.bus.call(self.write_path, CHAR, "WriteValue", "aya{sv}", (chunk, {"type": ("s", self.write_type)}))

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
    _disconnect(self.bus, self.dev_path)
    self.bus.close()


def _disconnect(bus, dev_path):
  try:
    bus.call(dev_path, DEVICE, "Disconnect", timeout=5)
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


def _fd_socket(fd):
  """A socket from an fd BlueZ passed (jeepney FileDescriptor)."""
  return fd.to_socket() if hasattr(fd, "to_socket") else socket.socket(fileno=int(fd))


def gatt_serial(address, bus_factory=open_bus, clock=time.monotonic, sleep=time.sleep):
  """Connect to the BLE dongle at address and return its GattSerial (raises OSError)."""
  bus = bus_factory()
  dev_path = device_path(address)
  connected = notify_sock = write_sock = None
  try:
    if dev_path not in bus.objects():
      _discover(bus, dev_path, clock, sleep)
    connected = True
    bus.call(dev_path, DEVICE, "Connect", timeout=CONNECT_S)
    end = clock() + CONNECT_S
    while not bus.prop(dev_path, DEVICE, "ServicesResolved"):
      if clock() >= end:
        raise OSError("BLE services not resolved")
      sleep(POLL_S)
    notify, write = pick(characteristics(bus.objects(), dev_path))
    fd, _mtu = bus.call(notify[0], CHAR, "AcquireNotify", "a{sv}", ({},))
    notify_sock = _fd_socket(fd)
    write_type = "command" if "write-without-response" in write[3] else "request"
    if write_type == "command":
      try:
        fd, _mtu = bus.call(write[0], CHAR, "AcquireWrite", "a{sv}", ({},))
        write_sock = _fd_socket(fd)
      except OSError:
        write_sock = None   # WriteValue calls instead
    return GattSerial(bus, dev_path, notify_sock, write_sock, write[0], write_type)
  except BaseException:
    for s in (notify_sock, write_sock):
      if s is not None:
        try:
          s.close()
        except OSError:
          pass
    if connected:
      _disconnect(bus, dev_path)
    bus.close()
    raise
