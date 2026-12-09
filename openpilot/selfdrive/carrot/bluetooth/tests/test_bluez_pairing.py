"""Pairing a phone from Carrot Web: the adapter is pairable only while pairing, phones are not Connect()ed, and a
phone can pair from its own settings during the find-me window (each prompt still answered here)."""
import asyncio

from jeepney import DBusAddress, HeaderFields, new_method_call
from jeepney.low_level import MessageType

from openpilot.selfdrive.carrot.bluetooth import bluez

ADAPTER = '/org/bluez/hci0'
PHONE, PHONE_MAC = ADAPTER + '/dev_02_00_00_00_00_01', '02:00:00:00:00:01'
REMOTE, REMOTE_MAC = ADAPTER + '/dev_02_00_00_00_00_02', '02:00:00:00:00:02'
STRANGER = ADAPTER + '/dev_02_00_00_00_00_03'
OWNER = ':1.9'


class Router:
  def __init__(self):
    self.sent = []

  async def send(self, message):
    self.sent.append(message)


class Fake(bluez.Bluez):
  def __init__(self, pairable=False, fail_pair=None):
    super().__init__()
    self.router = Router()
    self.owner = OWNER
    self.adapter = {'Pairable': pairable, 'Discoverable': False, 'Alias': 'comma-test', 'Address': '02:00:00:00:00:00'}
    self.devices = {PHONE: {'Address': PHONE_MAC, 'Name': 'Test Phone', 'Icon': 'phone'},
                    REMOTE: {'Address': REMOTE_MAC, 'Name': 'Yiser-J6', 'Icon': 'input-keyboard'},
                    STRANGER: {'Address': '02:00:00:00:00:03', 'Name': 'Someone', 'Icon': 'phone'}}
    self.fail_pair = fail_pair
    self.calls = []
    self.pairable_during_pair = None

  async def ensure(self):
    pass

  async def register_agent(self):
    self.agent_registered = True

  async def objects(self):
    def wrap(values):
      return {key: ('v', value) for key, value in values.items()}
    return {ADAPTER: {bluez.ADAPTER: wrap(self.adapter)}, **{path: {bluez.DEVICE: wrap(props)} for path, props in self.devices.items()}}

  async def call(self, path, interface, method, signature=None, body=(), reply_timeout=10):
    self.calls.append((path, method, body[1] if method == 'Set' else None))
    if method == 'GetAll':
      values = self.adapter if body[0] == bluez.ADAPTER else self.devices[path]
      return ({key: ('v', value) for key, value in values.items()},)
    if method == 'Set' and body[0] == bluez.ADAPTER:
      self.adapter[body[1]] = body[2][1]
    if method == 'Pair':
      self.pairable_during_pair = self.adapter['Pairable']
      await asyncio.sleep(0.01)
      if self.fail_pair:
        raise RuntimeError(self.fail_pair)
    return ()

  def methods(self, path=None):
    return [method for at, method, _ in self.calls if path is None or at == path]


def agent_call(method, path, *rest, signature='o'):
  message = new_method_call(DBusAddress(bluez.AGENT, bus_name='org.bluez', interface='org.bluez.Agent1'), method, signature,
                            (path, *rest))
  message.header.fields[HeaderFields.sender] = OWNER
  return message


async def until(condition, within=1.0):
  loop = asyncio.get_running_loop()
  end = loop.time() + within
  while not condition():
    assert loop.time() < end, 'timed out'
    await asyncio.sleep(0.005)


def test_pairing_from_here_makes_the_adapter_pairable_for_the_pairing_only():
  async def run():
    client = Fake()
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pairable_during_pair is True, 'not pairable: the kernel makes it a no-bonding pairing (no stored key)'
    assert client.adapter['Pairable'] is False, 'put back afterwards'
    assert client.pair == {'state': 'paired', 'address': PHONE_MAC, 'phone': True}
    assert 'Connect' not in client.methods(PHONE), 'a phone serves no profile Connect would try'
    assert (PHONE, 'Set', 'Trusted') in client.calls
  asyncio.run(run())


def test_an_input_device_is_still_connected_after_pairing():
  async def run():
    client = Fake()
    await client.start_pair(REMOTE_MAC)
    await client.pair_task
    assert client.pair['phone'] is False and client.methods(REMOTE)[-1] == 'Connect'
  asyncio.run(run())


def test_an_adapter_that_was_already_pairable_stays_so():
  async def run():
    client = Fake(pairable=True)
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.adapter['Pairable'] is True
    assert not [call for call in client.calls if call[0] == ADAPTER and call[1] == 'Set'], 'nothing to raise or put back'
  asyncio.run(run())


def test_a_failed_pairing_also_puts_pairable_back():
  async def run():
    client = Fake(fail_pair='org.bluez.Error.AuthenticationFailed')
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pair['state'] == 'error' and 'AuthenticationFailed' in client.pair['error']
    assert client.adapter['Pairable'] is False and not client.pairable_holders
  asyncio.run(run())


def test_the_find_me_window_lets_a_phone_pair_from_its_settings_with_the_users_answer():
  async def run():
    client = Fake()
    await client.set_visible(True)
    assert client.adapter['Discoverable'] is True and client.adapter['Pairable'] is True
    snapshot = await client.snapshot()
    assert 115 <= snapshot['visible'] <= 120 and snapshot['adapters'][0]['name'] == 'comma-test'
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 123456, signature='ou')))
    await until(lambda: client.prompt is not None)
    assert client.prompt['kind'] == 'RequestConfirmation' and client.prompt['value'] == '123456'
    assert client.prompt['name'] == 'Someone' and client.prompt['address'] == '02:00:00:00:00:03'
    client.respond(client.prompt['id'], True)
    await reply
    assert client.router.sent[-1].header.message_type == MessageType.method_return
    await client.set_visible(False)
    assert client.adapter['Discoverable'] is False and client.adapter['Pairable'] is False
    assert (await client.snapshot())['visible'] == 0
  asyncio.run(run())


def test_outside_the_window_a_device_not_paired_from_here_is_refused():
  async def run():
    client = Fake()
    await client.agent_reply(agent_call('RequestConfirmation', STRANGER, 123456, signature='ou'))
    assert client.prompt is None
    assert client.router.sent[-1].header.message_type == MessageType.error
    assert client.router.sent[-1].header.fields[HeaderFields.error_name] == 'org.bluez.Error.Rejected'
  asyncio.run(run())


def test_while_pairing_from_here_other_devices_are_refused_even_in_the_window():
  async def run():
    client = Fake()
    await client.set_visible(True)
    client.target = PHONE
    await client.agent_reply(agent_call('RequestConfirmation', STRANGER, 1, signature='ou'))
    assert client.router.sent[-1].header.message_type == MessageType.error
  asyncio.run(run())


def test_the_window_closes_by_itself(monkeypatch):
  monkeypatch.setattr(bluez, 'VISIBLE_S', 0.05)

  async def run():
    client = Fake()
    await client.set_visible(True)
    await until(lambda: client.visible_until is None)
    assert client.adapter['Discoverable'] is False and client.adapter['Pairable'] is False
  asyncio.run(run())


def test_a_pairing_inside_the_window_leaves_pairable_to_the_window():
  async def run():
    client = Fake()
    await client.set_visible(True)
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.adapter['Pairable'] is True, 'the window still holds it'
    await client.end_visible()
    assert client.adapter['Pairable'] is False
  asyncio.run(run())


def test_cancel_answers_a_prompt_from_the_window_with_no():
  async def run():
    client = Fake()
    await client.set_visible(True)
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 42, signature='ou')))
    await until(lambda: client.prompt is not None)
    await client.cancel_pair()
    await reply
    assert client.router.sent[-1].header.fields[HeaderFields.error_name] == 'org.bluez.Error.Rejected'
  asyncio.run(run())


def test_closing_ends_the_window():
  async def run():
    client = Fake()
    await client.set_visible(True)
    await client.close()
    assert client.adapter['Discoverable'] is False and client.adapter['Pairable'] is False
  asyncio.run(run())


def test_snapshot_reports_bonded_and_icon():
  async def run():
    client = Fake()
    client.devices[PHONE].update(Paired=True, Bonded=False)
    client.devices[REMOTE].update(Paired=True)   # BlueZ before 5.62 has no Bonded
    devices = {device['address']: device for device in (await client.snapshot())['devices']}
    assert devices[PHONE_MAC]['bonded'] is False and devices[PHONE_MAC]['icon'] == 'phone'
    assert devices[REMOTE_MAC]['bonded'] is True
  asyncio.run(run())
