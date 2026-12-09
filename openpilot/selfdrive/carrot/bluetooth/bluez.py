"""BlueZ D-Bus client and application-scoped pairing agent (no shell parsing)."""
import asyncio
from contextlib import suppress
import uuid

from jeepney import DBusAddress, HeaderFields, MatchRule, new_method_call, new_method_return, new_error
from jeepney.io.asyncio import open_dbus_router
from jeepney.wrappers import unwrap_msg

from .model import address

AGENT = '/org/carrot/BluetoothAgent'
DEVICE = 'org.bluez.Device1'
ADAPTER = 'org.bluez.Adapter1'
PROPERTIES = 'org.freedesktop.DBus.Properties'
VISIBLE_S = 120   # how long a phone can find the comma and pair from its own Bluetooth settings
REPAIR_SETTLE_S = 1   # after dropping a link that holds only a temporary key, before pairing again
NAVDY_PHONE_UUID = '1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e'   # the phone bridge app's service (navdy/phone_link.py)


def properties(values):
  return {key: value[1] for key, value in values.items()}


def is_phone(props):
  """BlueZ gives Icon only when the Class of Device or Appearance says what the device is; the major class itself
  (2 = phone) and the bridge app's service tell as well."""
  device_class = props.get('Class')
  return (props.get('Icon') == 'phone' or (isinstance(device_class, int) and (device_class >> 8) & 0x1f == 2)
          or any(str(uuid_).lower() == NAVDY_PHONE_UUID for uuid_ in props.get('UUIDs', [])))


class Bluez:
  def __init__(self):
    self.context = self.router = self.agent_task = self.pair_task = self.scan_task = None
    self.lock = asyncio.Lock()
    self.agent_registered = False
    self.owner = None
    self.target = None
    self.prompt = None
    self.answer = None
    self.pair = {'state': 'idle'}
    # The comma's adapter is normally not pairable. The kernel then makes even a pairing the comma starts a no-bonding
    # one (hci_io_capa_request_evt): the link key is not kept, BlueZ reports Paired yes but Bonded no, and the device is
    # gone after a disconnect or reboot (the Navdy phone link refuses such a phone). Pairable is raised only while one
    # of these holds it and put back afterwards.
    self.pairable_holders = set()
    self.pairable_restore = None       # (adapter path, value to put back) from the first raise until it is put back
    self.discoverable_restore = None   # the same for Discoverable, which only the find-me window raises
    self.visible_until = None          # loop time the find-me window ends, while open
    self.visible_task = None
    self.visible_generation = 0        # an expiry timer only closes the window it was started for
    self.prompt_device = None          # device path of the pending prompt
    # Every adapter flag change and put-back runs under this, the expiry timer and pairing tasks included: without it
    # an old window's put-back could lower the flags of a new window or of a pairing that just read them as raised.
    self.flags = asyncio.Lock()

  async def call(self, path, interface, method, signature=None, body=(), reply_timeout=10):
    message = new_method_call(DBusAddress(path, bus_name='org.bluez', interface=interface), method, signature, body)
    return unwrap_msg(await asyncio.wait_for(self.router.send_and_get_reply(message), reply_timeout))

  async def ensure(self):
    async with self.lock:
      if self.router is None:
        self.context = open_dbus_router('SYSTEM')
        self.router = await self.context.__aenter__()
        self.agent_task = asyncio.create_task(self.serve_agent())

  async def objects(self):
    await self.ensure()
    return (await self.call('/', 'org.freedesktop.DBus.ObjectManager', 'GetManagedObjects'))[0]

  async def locate(self, mac):
    mac = address(mac)
    for path, interfaces in (await self.objects()).items():
      if DEVICE in interfaces and properties(interfaces[DEVICE]).get('Address', '').upper() == mac:
        return path
    raise ValueError('device not found; scan again')

  async def adapter_path(self):
    adapters = [p for p, interfaces in (await self.objects()).items() if ADAPTER in interfaces]
    if not adapters:
      raise ValueError('Bluetooth adapter unavailable')
    return adapters[0]

  async def props(self, path, interface):
    return properties((await self.call(path, PROPERTIES, 'GetAll', 's', (interface,)))[0])

  async def set_flag(self, path, interface, name, value):
    await self.call(path, PROPERTIES, 'Set', 'ssv', (interface, name, ('b', value)))

  # The put-back state is recorded before a flag is written (a write that times out may still have applied) and kept
  # until a put-back succeeds, so a failed or interrupted one is retried by the next release or by close().
  async def _hold_pairable(self, adapter, holder):
    first = not self.pairable_holders
    if self.pairable_restore is None:
      self.pairable_restore = (adapter, bool((await self.props(adapter, ADAPTER)).get('Pairable', False)))
    self.pairable_holders.add(holder)
    if first and not self.pairable_restore[1]:
      try:
        await self.set_flag(adapter, ADAPTER, 'Pairable', True)
      except BaseException:
        await self._release_pairable(holder)
        raise

  async def _release_pairable(self, holder):
    self.pairable_holders.discard(holder)
    if self.pairable_holders or self.pairable_restore is None:
      return
    adapter, before = self.pairable_restore
    if not before:
      try:
        await self.set_flag(adapter, ADAPTER, 'Pairable', False)
      except Exception:
        return
    self.pairable_restore = None

  async def release_pairable(self, holder):
    async with self.flags:
      await self._release_pairable(holder)

  async def register_agent(self, default=False):
    await self.ensure()
    if not self.agent_registered:
      owner_request = new_method_call(DBusAddress('/org/freedesktop/DBus', bus_name='org.freedesktop.DBus',
        interface='org.freedesktop.DBus'), 'GetNameOwner', 's', ('org.bluez',))
      self.owner = unwrap_msg(await asyncio.wait_for(self.router.send_and_get_reply(owner_request), 5))[0]
      await self.call('/org/bluez', 'org.bluez.AgentManager1', 'RegisterAgent', 'os', (AGENT, 'KeyboardDisplay'))
      self.agent_registered = True
    if default:
      # A pairing the phone starts reaches only the default agent (BlueZ asks agent_get(NULL) for it); Pair() called
      # from here uses the caller's own agent. Unregistering at the end of the window gives back any earlier default.
      await self.call('/org/bluez', 'org.bluez.AgentManager1', 'RequestDefaultAgent', 'o', (AGENT,))

  async def _unregister_agent(self):
    if self.agent_registered and self.router is not None and not (self.pair_task and not self.pair_task.done()):
      self.agent_registered = False
      with suppress(Exception):
        await self.call('/org/bluez', 'org.bluez.AgentManager1', 'UnregisterAgent', 'o', (AGENT,))

  def window_open(self):
    return self.visible_until is not None and asyncio.get_running_loop().time() < self.visible_until

  def visible_left(self):
    if self.visible_until is None:
      return 0
    return max(0, round(self.visible_until - asyncio.get_running_loop().time()))

  def allowed(self, path):
    """Whose prompt may be answered now: the device being paired from here, or, with no pairing started here, any
    device while the find-me window is open (it is the one pairing from its own settings). Checked again at the answer."""
    return path is not None and (path == self.target or (self.target is None and self.window_open()))

  def drop_prompt(self):
    if self.answer and not self.answer.done():
      self.answer.set_result(False)
    self.prompt = self.prompt_device = None

  async def set_visible(self, enabled):
    """Open (or close) a window in which a phone finds the comma by name and pairs from its own Bluetooth settings.
    Every pairing prompt in it still needs the user's answer here. Discoverable implies connectable in BlueZ, and
    turning it off ends both; the adapter's DiscoverableTimeout stays as a backstop if this process dies."""
    if not enabled:
      await self.end_visible()
      return
    if self.pair_task and not self.pair_task.done():
      raise ValueError('pairing already in progress')
    adapter = await self.adapter_path()
    async with self.flags:   # agent (un)registration too: an ending window must not unregister a new window's agent
      self.visible_generation += 1
      generation = self.visible_generation
      try:
        await self.register_agent(default=True)
        if 'visible' not in self.pairable_holders:
          await self._hold_pairable(adapter, 'visible')
        if self.discoverable_restore is None:
          self.discoverable_restore = (adapter, bool((await self.props(adapter, ADAPTER)).get('Discoverable', False)))
        await self.set_flag(adapter, ADAPTER, 'Discoverable', True)
      except BaseException:
        await self._close_window()
        await self._unregister_agent()
        raise
      self.visible_until = asyncio.get_running_loop().time() + VISIBLE_S

    async def expire():
      await asyncio.sleep(VISIBLE_S)
      async with self.flags:
        if generation == self.visible_generation and self.visible_until is not None:
          await self._close_window()
          await self._unregister_agent()
    if self.visible_task and not self.visible_task.done():
      self.visible_task.cancel()   # it would find a newer generation anyway
    self.visible_task = asyncio.create_task(expire())

  async def _close_window(self):
    self.visible_until = None
    if self.prompt_device is not None and self.prompt_device != self.target:
      self.drop_prompt()   # a phone's prompt from the window cannot be answered once the window is shut
    if self.discoverable_restore is not None:
      adapter, before = self.discoverable_restore
      try:
        if not before:
          await self.set_flag(adapter, ADAPTER, 'Discoverable', False)
        self.discoverable_restore = None
      except Exception:
        pass
    await self._release_pairable('visible')

  async def end_visible(self):
    task, self.visible_task = self.visible_task, None
    if task and not task.done():
      task.cancel()
    async with self.flags:
      await self._close_window()
      await self._unregister_agent()

  async def snapshot(self):
    adapters, devices = [], []
    for _path, interfaces in (await self.objects()).items():
      if ADAPTER in interfaces:
        props = properties(interfaces[ADAPTER])
        adapters.append({'address': props.get('Address'), 'name': props.get('Alias', props.get('Name', '')),
                         'powered': props.get('Powered', False), 'discovering': props.get('Discovering', False),
                         'discoverable': props.get('Discoverable', False), 'pairable': props.get('Pairable', False)})
      if DEVICE in interfaces:
        props = properties(interfaces[DEVICE])
        devices.append({'address': props.get('Address'), 'name': props.get('Name', props.get('Alias', '')), 'phone': is_phone(props),
                        'paired': props.get('Paired', False), 'connected': props.get('Connected', False),
                        # Bonded (BlueZ 5.62+) is whether the link key is kept; older BlueZ only reports Paired.
                        'bonded': props.get('Bonded', props.get('Paired', False)), 'icon': props.get('Icon', ''),
                        'trusted': props.get('Trusted', False), 'uuids': props.get('UUIDs', []),
                        'rssi': props.get('RSSI'), 'battery': properties(interfaces.get('org.bluez.Battery1', {})).get('Percentage')})
    return {'adapters': adapters, 'devices': devices, 'pair': self.pair, 'prompt': self.prompt,
            'visible': self.visible_left()}

  async def scan(self):
    if self.scan_task and not self.scan_task.done():
      return
    path = await self.adapter_path()
    await self.call(path, ADAPTER, 'StartDiscovery')

    async def stop():
      try:
        await asyncio.sleep(30)
      finally:
        with suppress(Exception):
          await self.call(path, ADAPTER, 'StopDiscovery')
    self.scan_task = asyncio.create_task(stop())

  async def device_action(self, mac, action):
    path = await self.locate(mac)
    if action == 'forget':
      await self.call(path.rsplit('/', 1)[0], ADAPTER, 'RemoveDevice', 'o', (path,))
    else:
      await self.call(path, DEVICE, {'connect': 'Connect', 'disconnect': 'Disconnect'}[action], reply_timeout=30)

  async def start_pair(self, mac):
    if self.pair_task and not self.pair_task.done():
      raise ValueError('pairing already in progress')
    path = await self.locate(mac)
    before = await self.props(path, DEVICE)
    if before.get('Paired') and before.get('Bonded', True):
      # Pair() would only end in AlreadyExists, and a cancel meanwhile would send CancelPairing to a bonded device.
      raise ValueError('already paired')
    # One pairing at a time: a phone pairing from its own settings in the find-me window is refused from here on.
    await self.end_visible()
    # A phone serves none of the profiles Connect would try (the Navdy phone link opens its own RFCOMM channel), so
    # connecting it would only fail and show as a pairing error. Input devices are connected as before.
    phone = is_phone(before)
    async with self.flags:
      await self.register_agent()
      await self._hold_pairable(path.rsplit('/', 1)[0], 'pair')
    self.drop_prompt()
    self.target = path
    self.pair = {'state': 'pairing', 'address': address(mac), 'phone': phone}

    async def run():
      try:
        if before.get('Paired') and before.get('Connected'):
          # Paired without a kept key: the kernel still holds this connection's temporary key and answers a new
          # pairing with "already paired" until the link is gone (it drops that key on disconnect).
          await self.call(path, DEVICE, 'Disconnect', reply_timeout=10)
          await asyncio.sleep(REPAIR_SETTLE_S)
        await self.call(path, DEVICE, 'Pair', reply_timeout=90)
        # Paired: from here a cancel must not reach CancelPairing, which on a device with no pairing in progress makes
        # BlueZ remove the bond it just made.
        self.target = None
        await self.set_flag(path, DEVICE, 'Trusted', True)
        after = await self.props(path, DEVICE)
        if not after.get('Bonded', after.get('Paired', False)):
          # The pairing worked but the kernel kept no key (store hint off): gone after a disconnect or reboot.
          self.pair = {'state': 'error', 'address': address(mac), 'phone': phone, 'unbonded': True,
                       'error': 'paired without a stored link key'}
          return
        self.pair = {'state': 'paired', 'address': address(mac), 'phone': phone}
        if not phone:
          try:
            await self.call(path, DEVICE, 'Connect', reply_timeout=20)
          except Exception as exc:
            self.pair['error'] = str(exc)
      except asyncio.CancelledError:
        if self.pair['state'] == 'pairing':
          self.pair = {'state': 'cancelled', 'address': address(mac), 'phone': phone}
        raise
      except Exception as exc:
        self.pair = {'state': 'error', 'address': address(mac), 'phone': phone, 'error': str(exc)}
      finally:
        self.target = None
        self.drop_prompt()
        self.answer = None
        # Shielded: a second cancel (close() after a cancel) must not cut the put-back short.
        await asyncio.shield(self.release_pairable('pair'))
    self.pair_task = asyncio.create_task(run())

  async def cancel_pair(self):
    pending = self.answer is not None and not self.answer.done()
    self.drop_prompt()   # turning the prompt down ends that pairing in BlueZ by itself
    if self.target and not pending:
      # Only while Pair() is in flight with no prompt up. (If BlueZ finishes the pairing in the instant before this
      # arrives, CancelPairing removes the new bond: that narrow race remains.)
      with suppress(Exception):
        await self.call(self.target, DEVICE, 'CancelPairing')
    if self.pair_task and not self.pair_task.done():
      self.pair_task.cancel()
      with suppress(asyncio.CancelledError):
        await self.pair_task

  def respond(self, prompt_id, value):
    if not self.prompt or self.prompt['id'] != prompt_id or not self.answer or self.answer.done():
      raise ValueError('pairing prompt expired')
    if not self.allowed(self.prompt_device):
      self.drop_prompt()
      raise ValueError('pairing prompt expired')
    kind = self.prompt['kind']
    if value is not False:
      if kind in ('RequestConfirmation', 'RequestAuthorization', 'AuthorizeService') and value is not True:
        raise ValueError('confirmation must be boolean')
      if kind == 'RequestPasskey' and (not str(value).isdigit() or len(str(value)) > 6):
        raise ValueError('passkey must contain 1 to 6 digits')
      if kind == 'RequestPinCode' and (not isinstance(value, str) or not 1 <= len(value) <= 16):
        raise ValueError('PIN must contain 1 to 16 characters')
    self.answer.set_result(value)

  async def serve_agent(self):
    tasks = set()
    try:
      with self.router.filter(MatchRule(type='method_call', path=AGENT), bufsize=16) as queue:
        while True:
          task = asyncio.create_task(self.agent_reply(await queue.get()))
          tasks.add(task)
          task.add_done_callback(tasks.discard)
    finally:
      for task in tasks:
        task.cancel()
      await asyncio.gather(*tasks, return_exceptions=True)

  async def describe(self, path):
    """Name and address of the device asking, for the prompt (a phone pairing from its own settings is not in the list)."""
    try:
      props = await self.props(path, DEVICE)
      return {'address': props.get('Address', ''), 'name': props.get('Name', props.get('Alias', ''))}
    except Exception:
      return {'address': '', 'name': ''}

  async def agent_reply(self, message):
    method = message.header.fields.get(HeaderFields.member)
    try:
      if message.header.fields.get(HeaderFields.sender) != self.owner or message.header.fields.get(HeaderFields.interface) != 'org.bluez.Agent1':
        reply = new_error(message, 'org.bluez.Error.Rejected')
      elif method in ('Cancel', 'Release'):
        self.drop_prompt()
        reply = new_method_return(message)
      elif not message.body or not self.allowed(message.body[0]):
        reply = new_error(message, 'org.bluez.Error.Rejected')
      elif method in ('DisplayPinCode', 'DisplayPasskey'):
        self.prompt_device = message.body[0]
        self.prompt = {'id': uuid.uuid4().hex, 'kind': method, **await self.describe(message.body[0]),
                       'value': str(message.body[1]).zfill(6) if method == 'DisplayPasskey' else str(message.body[1])}
        reply = new_method_return(message)
      elif method in ('RequestConfirmation', 'RequestAuthorization', 'AuthorizeService', 'RequestPinCode', 'RequestPasskey'):
        if self.answer and not self.answer.done():
          raise ValueError('another pairing prompt is pending')
        answer = self.answer = asyncio.get_running_loop().create_future()
        self.prompt_device = message.body[0]
        described = await self.describe(message.body[0])
        if not answer.done():   # a cancel or the window's end while the name was looked up already said no
          self.prompt = {'id': uuid.uuid4().hex, 'kind': method, **described,
                         'value': str(message.body[1]).zfill(6) if method == 'RequestConfirmation' else ''}
        try:
          value = await asyncio.wait_for(answer, 60)
        finally:
          if self.answer is answer:   # answered, timed out or cancelled: this prompt is over either way
            self.prompt = self.prompt_device = self.answer = None
        if value is not False and not self.allowed(message.body[0]):
          value = False   # the window closed or another pairing started while the user looked at it
        if value is False:
          reply = new_error(message, 'org.bluez.Error.Rejected')
        elif method == 'RequestPinCode':
          reply = new_method_return(message, 's', (value,))
        elif method == 'RequestPasskey':
          reply = new_method_return(message, 'u', (int(value),))
        else:
          reply = new_method_return(message)
      else:
        reply = new_error(message, 'org.bluez.Error.Rejected')
    except (Exception, asyncio.CancelledError):
      reply = new_error(message, 'org.bluez.Error.Canceled')
    with suppress(Exception):
      await self.router.send(reply)

  async def close(self):
    await self.cancel_pair()
    if self.router is not None:
      timer = self.visible_task
      await self.end_visible()
      if timer:
        with suppress(Exception, asyncio.CancelledError):
          await timer
      async with self.flags:
        await self._release_pairable('pair')   # retries a put-back that failed earlier
    for task in (self.scan_task, self.agent_task):
      if task:
        task.cancel()
        with suppress(Exception, asyncio.CancelledError):
          await task
    if self.context:
      with suppress(Exception):
        await self.context.__aexit__(None, None, None)
    self.context = self.router = None
    self.agent_registered = False
