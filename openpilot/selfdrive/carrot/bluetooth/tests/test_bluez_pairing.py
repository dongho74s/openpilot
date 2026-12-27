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
  def __init__(self, pairable=False, fail_pair=None, discoverable=False, bonds=True):
    super().__init__()
    self.router = Router()
    self.owner = OWNER
    self.adapter = {'Pairable': pairable, 'Discoverable': discoverable, 'Alias': 'comma-test', 'Address': '02:00:00:00:00:00'}
    self.devices = {PHONE: {'Address': PHONE_MAC, 'Name': 'Test Phone', 'Icon': 'phone'},
                    REMOTE: {'Address': REMOTE_MAC, 'Name': 'Yiser-J6', 'Icon': 'input-keyboard'},
                    STRANGER: {'Address': '02:00:00:00:00:03', 'Name': 'Someone', 'Icon': 'phone'}}
    self.fail_pair = fail_pair
    self.bonds = bonds          # whether the kernel keeps the key of a pairing (Bonded after Pair)
    self.calls = []
    self.pairable_during_pair = None
    self.default_requests = 0
    self.fail_set = {}          # (name, value) -> exception raised once, after the write applied (a lost reply)
    self.fail_call = {}         # method -> exception raised once, before anything applied
    self.after_pair = {}        # properties a successful Pair() adds (a service search's UUIDs, say)
    self.refuse_set = {}        # (name, value) -> exception raised once, before the write applied
    self.lose_reply = set()     # methods that apply in BlueZ but whose reply never arrives (once each)
    self.bluez_agent = False    # BlueZ's own view: our agent registered, and whether it is the default
    self.bluez_default = False
    self.hold = {}              # (path, method or Set name+value) -> event the call waits for

  async def ensure(self):
    pass

  async def register_agent(self, default=False):
    self.agent_registered = True
    self.default_requests += bool(default)
    self.agent_default = self.agent_default or default

  async def objects(self):
    def wrap(values):
      return {key: ('v', value) for key, value in values.items()}
    return {ADAPTER: {bluez.ADAPTER: wrap(self.adapter)}, **{path: {bluez.DEVICE: wrap(props)} for path, props in self.devices.items()}}

  async def call(self, path, interface, method, signature=None, body=(), reply_timeout=10):
    self.calls.append((path, method, body[1] if method == 'Set' else None))
    key = (path, f'{body[1]}={body[2][1]}' if method == 'Set' else method)
    if key in self.hold:
      await self.hold[key].wait()
    if method in self.fail_call:
      raise self.fail_call.pop(method)
    if method == 'Set' and (body[1], body[2][1]) in self.refuse_set:
      raise self.refuse_set.pop((body[1], body[2][1]))
    if method == 'RegisterAgent':
      if self.bluez_agent:
        raise Refused('org.bluez.Error.AlreadyExists')
      self.bluez_agent = True
      self.bluez_default = True   # BlueZ 5.72 makes the first agent the default when none is set (none here)
    if method == 'UnregisterAgent':
      if not self.bluez_agent:
        raise Refused('org.bluez.Error.DoesNotExist')
      self.bluez_agent = self.bluez_default = False
    if method == 'RequestDefaultAgent':
      if not self.bluez_agent:
        raise Refused('org.bluez.Error.DoesNotExist')
      self.bluez_default = True
    if method in self.lose_reply:
      self.lose_reply.discard(method)
      raise TimeoutError(method)
    if method == 'GetAll':
      values = self.adapter if body[0] == bluez.ADAPTER else self.devices[path]
      return ({key: ('v', value) for key, value in values.items()},)
    if method == 'Set' and body[0] == bluez.ADAPTER:
      self.adapter[body[1]] = body[2][1]
      error = self.fail_set.pop((body[1], body[2][1]), None)
      if error:
        raise error
    if method == 'Pair':
      self.pairable_during_pair = self.adapter['Pairable']
      await asyncio.sleep(0.01)
      if self.fail_pair:
        raise RuntimeError(self.fail_pair)
      self.devices[path].update(Paired=True, Bonded=self.bonds, **self.after_pair)
    if method == 'Disconnect':
      self.devices[path]['Connected'] = False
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


def test_pairing_from_here_closes_the_window_first():
  async def run():
    client = Fake()
    await client.set_visible(True)
    await client.start_pair(PHONE_MAC)
    assert client.visible_until is None and client.adapter['Discoverable'] is False
    assert client.pairable_holders == {'pair'}
    await client.pair_task
    assert client.adapter['Pairable'] is False and client.pairable_during_pair is True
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
    assert devices[PHONE_MAC]['phone'] is True and devices[REMOTE_MAC]['phone'] is False
  asyncio.run(run())


def reply_kind(client):
  last = client.router.sent[-1]
  return last.header.fields.get(HeaderFields.error_name) or 'ok'


def test_the_window_makes_this_the_default_agent_and_gives_it_back():
  async def run():
    client = Fake()
    await client.set_visible(True)
    assert client.default_requests == 1, 'a pairing the phone starts reaches only the default agent'
    await client.end_visible()
    assert 'UnregisterAgent' in client.methods() and not client.agent_registered
  asyncio.run(run())


def test_a_prompt_from_the_window_cannot_be_answered_after_it_shuts():
  async def run():
    client = Fake()
    await client.set_visible(True)
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 7, signature='ou')))
    await until(lambda: client.prompt is not None)
    prompt_id = client.prompt['id']
    await client.set_visible(False)
    await reply
    assert reply_kind(client) == 'org.bluez.Error.Rejected'
    try:
      client.respond(prompt_id, True)
      raise AssertionError('answered after the window shut')
    except ValueError:
      pass
  asyncio.run(run())


def test_an_answer_that_arrives_after_the_window_expired_is_a_no(monkeypatch):
  async def run():
    client = Fake()
    await client.set_visible(True)
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 7, signature='ou')))
    await until(lambda: client.prompt is not None)
    client.visible_until = asyncio.get_running_loop().time() - 1   # the timer has not run yet, the window is over
    try:
      client.respond(client.prompt['id'], True)
      raise AssertionError('answered after the window ended')
    except ValueError:
      pass
    await reply
    assert reply_kind(client) == 'org.bluez.Error.Rejected'
  asyncio.run(run())


def test_starting_a_pairing_here_turns_down_a_phones_pending_prompt():
  async def run():
    client = Fake()
    await client.set_visible(True)
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 7, signature='ou')))
    await until(lambda: client.prompt is not None)
    await client.start_pair(PHONE_MAC)
    await reply
    assert reply_kind(client) == 'org.bluez.Error.Rejected' and client.prompt is None
    await client.pair_task
  asyncio.run(run())


def test_an_old_expiry_cannot_shut_a_window_opened_meanwhile(monkeypatch):
  monkeypatch.setattr(bluez, 'VISIBLE_S', 0.01)

  async def run():
    client = Fake()
    lowering = client.hold[(ADAPTER, 'Discoverable=False')] = asyncio.Event()
    await client.set_visible(True)
    await until(lambda: client.visible_until is None)   # the expiry has started and is stuck lowering Discoverable
    monkeypatch.setattr(bluez, 'VISIBLE_S', 30)
    reopen = asyncio.create_task(client.set_visible(True))
    await asyncio.sleep(0.02)
    del client.hold[(ADAPTER, 'Discoverable=False')]
    lowering.set()
    await reopen
    assert client.adapter['Discoverable'] is True and client.adapter['Pairable'] is True
    assert client.visible_left() > 20 and client.agent_registered
    await client.end_visible()
  asyncio.run(run())


def test_a_put_back_that_failed_is_retried_by_close():
  async def run():
    client = Fake()
    await client.set_visible(True)
    client.fail_set[('Pairable', False)] = TimeoutError()
    client.hold[(ADAPTER, 'Pairable=False')] = asyncio.Event()   # never answers: the write is lost
    task = asyncio.create_task(client.end_visible())
    await asyncio.sleep(0.02)
    task.cancel()
    del client.hold[(ADAPTER, 'Pairable=False')]
    client.adapter['Pairable'] = True
    assert client.pairable_restore is not None, 'kept for a retry'
    await client.close()
    assert client.adapter['Pairable'] is False and client.pairable_restore is None
  asyncio.run(run())


def test_a_raise_whose_reply_was_lost_is_still_put_back():
  async def run():
    client = Fake()
    client.fail_set[('Pairable', True)] = TimeoutError()   # applied, but the reply never came
    try:
      await client.set_visible(True)
      raise AssertionError('should fail')
    except TimeoutError:
      pass
    assert client.adapter['Pairable'] is False and client.adapter['Discoverable'] is False
  asyncio.run(run())


def test_a_window_on_an_adapter_that_was_already_discoverable_leaves_it_so():
  async def run():
    client = Fake(discoverable=True)
    await client.set_visible(True)
    await client.end_visible()
    assert client.adapter['Discoverable'] is True and client.adapter['Pairable'] is False
  asyncio.run(run())


def test_cancelling_after_the_pairing_succeeded_never_sends_cancel_pairing():
  async def run():
    client = Fake()
    connecting = client.hold[(REMOTE, 'Connect')] = asyncio.Event()
    await client.start_pair(REMOTE_MAC)
    await until(lambda: client.pair['state'] == 'paired')
    await client.cancel_pair()
    assert 'CancelPairing' not in client.methods(), 'on a device with no pairing in progress it removes the new bond'
    assert client.pair['state'] == 'paired'
    connecting.set()
  asyncio.run(run())


def test_a_pairing_whose_key_was_not_kept_is_reported_as_such():
  async def run():
    client = Fake(bonds=False)
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pair['state'] == 'error' and client.pair['unbonded'] is True
  asyncio.run(run())


def test_pairing_again_drops_the_temporary_key_link_first(monkeypatch):
  monkeypatch.setattr(bluez, 'REPAIR_SETTLE_S', 0)

  async def run():
    client = Fake()
    client.devices[PHONE].update(Paired=True, Bonded=False, Connected=True)
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    methods = client.methods(PHONE)
    assert methods.index('Disconnect') < methods.index('Pair') and client.pair['state'] == 'paired'
  asyncio.run(run())


def test_a_bonded_device_is_not_paired_again():
  async def run():
    client = Fake()
    client.devices[PHONE].update(Paired=True, Bonded=True)
    try:
      await client.start_pair(PHONE_MAC)
      raise AssertionError('paired again')
    except ValueError as error:
      assert 'already paired' in str(error)
    assert 'Pair' not in client.methods() and client.pair_task is None
  asyncio.run(run())


def test_a_phone_is_known_without_an_icon():
  assert bluez.is_phone({'UUIDs': [bluez.NAVDY_PHONE_UUID.upper()]})
  assert bluez.is_phone({'Class': 0x5a020c})   # major class 2: phone
  assert not bluez.is_phone({'Class': 0x002540, 'Icon': 'input-keyboard'})

  async def run():
    client = Fake()
    client.devices[PHONE] = {'Address': PHONE_MAC, 'Name': 'No Icon', 'UUIDs': [bluez.NAVDY_PHONE_UUID]}
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pair['phone'] is True and 'Connect' not in client.methods(PHONE)
  asyncio.run(run())


class Refused(Exception):
  def __init__(self, name):
    super().__init__(name)
    self.name = name


def test_an_unregister_that_failed_keeps_the_agent_and_is_tried_again(monkeypatch):
  monkeypatch.setattr(bluez, 'RETRY_S', 0.01)

  async def run():
    client = Fake()
    await client.set_visible(True)
    client.fail_call['UnregisterAgent'] = Refused('org.bluez.Error.Failed')
    assert await client.end_visible() is False, 'still the default agent: not reported as done'
    assert client.agent_registered and client.agent_default
    await until(lambda: not client.agent_default)
    assert client.methods().count('UnregisterAgent') == 2 and not client.agent_registered
  asyncio.run(run())


def test_an_unregister_of_an_agent_bluez_no_longer_has_counts_as_done():
  async def run():
    client = Fake()
    await client.set_visible(True)
    client.fail_call['UnregisterAgent'] = Refused('org.bluez.Error.DoesNotExist')
    assert await client.end_visible() is True and not client.agent_registered
  asyncio.run(run())


def test_a_put_back_the_adapter_refused_is_reported_and_retried(monkeypatch):
  monkeypatch.setattr(bluez, 'RETRY_S', 0.01)

  async def run():
    client = Fake()
    await client.set_visible(True)
    client.fail_call['Set'] = Refused('org.bluez.Error.Busy')   # the Discoverable=False write
    try:
      await client.set_visible(False)
      raise AssertionError('reported as off')
    except ValueError:
      pass
    assert client.visible_left() == 0 and client.adapter['Discoverable'] is True
    await until(lambda: client.adapter['Discoverable'] is False and client.adapter['Pairable'] is False)
    await until(lambda: not client.put_back_pending())
  asyncio.run(run())


def test_opening_an_open_window_again_keeps_its_end():
  async def run():
    client = Fake()
    await client.set_visible(True)
    end = client.visible_until
    await client.set_visible(True)
    assert client.visible_until == end and client.default_requests == 1
    await client.end_visible()
  asyncio.run(run())


def test_the_window_is_never_longer_than_the_adapters_own_timeout():
  async def run():
    client = Fake()
    client.adapter['DiscoverableTimeout'] = 60
    await client.set_visible(True)
    assert 45 <= client.visible_left() <= 50, 'ends before BlueZ does, so the put-back here comes first'
    await client.end_visible()
  asyncio.run(run())


def test_a_displayed_passkey_never_covers_another_devices_question():
  async def run():
    client = Fake()
    await client.set_visible(True)
    reply = asyncio.create_task(client.agent_reply(agent_call('RequestConfirmation', STRANGER, 7, signature='ou')))
    await until(lambda: client.prompt is not None)
    first = client.prompt
    await client.agent_reply(agent_call('DisplayPasskey', PHONE, 123456, 0, signature='ouq'))
    assert client.router.sent[-1].header.fields[HeaderFields.error_name] == 'org.bluez.Error.Rejected'
    assert client.prompt == first
    client.respond(first['id'], True)
    await reply
    assert reply_kind(client) == 'ok'
    await client.end_visible()
  asyncio.run(run())


def test_a_passkey_whose_window_shut_during_the_name_lookup_is_not_shown():
  async def run():
    client = Fake()
    await client.set_visible(True)
    looking = client.hold[(STRANGER, 'GetAll')] = asyncio.Event()
    display = asyncio.create_task(client.agent_reply(agent_call('DisplayPasskey', STRANGER, 42, 0, signature='ouq')))
    await asyncio.sleep(0.01)
    await client.end_visible()
    looking.set()
    await display
    assert client.prompt is None and reply_kind(client) == 'org.bluez.Error.Rejected'
  asyncio.run(run())


def test_cancelling_while_the_old_link_is_dropped_sends_no_cancel_pairing(monkeypatch):
  monkeypatch.setattr(bluez, 'REPAIR_SETTLE_S', 0)

  async def run():
    client = Fake()
    client.devices[PHONE].update(Paired=True, Bonded=False, Connected=True)
    dropping = client.hold[(PHONE, 'Disconnect')] = asyncio.Event()
    await client.start_pair(PHONE_MAC)
    await until(lambda: 'Disconnect' in client.methods(PHONE))
    await client.cancel_pair()
    dropping.set()
    assert 'CancelPairing' not in client.methods() and 'Pair' not in client.methods()
    assert client.pair['state'] == 'cancelled'
  asyncio.run(run())


def test_a_phone_known_only_after_its_service_search_is_not_connected():
  async def run():
    client = Fake()
    client.devices[PHONE] = {'Address': PHONE_MAC, 'Name': 'Plain'}
    client.after_pair = {'UUIDs': [bluez.NAVDY_PHONE_UUID]}
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pair['phone'] is True and 'Connect' not in client.methods(PHONE)
  asyncio.run(run())


class Router2(Router):
  async def send_and_get_reply(self, message):
    from jeepney import new_method_return
    return new_method_return(message, 's', (OWNER,))


class RealAgent(Fake):
  """The real register_agent against BlueZ's agent bookkeeping in Fake.call."""
  def __init__(self, **kwargs):
    super().__init__(**kwargs)
    self.router = Router2()

  async def register_agent(self, default=False, again=True):
    await bluez.Bluez.register_agent(self, default, again)


def test_a_registration_whose_reply_was_lost_is_cleaned_up_and_the_next_window_works():
  async def run():
    client = RealAgent()
    client.lose_reply.add('RegisterAgent')
    try:
      await client.set_visible(True)
      raise AssertionError('should fail')
    except TimeoutError:
      pass
    assert not client.bluez_agent and not client.agent_registered, 'unregistered on the way out'
    await client.set_visible(True)
    assert client.bluez_agent and client.bluez_default
    assert await client.end_visible() is True and not client.bluez_agent
  asyncio.run(run())


def test_an_unregistration_whose_reply_was_lost_does_not_block_the_next_window():
  async def run():
    client = RealAgent()
    await client.set_visible(True)
    client.lose_reply.add('UnregisterAgent')
    assert await client.end_visible() is False and client.agent_registered and not client.bluez_agent
    await client.set_visible(True)   # BlueZ says DoesNotExist to the default request: registers again
    assert client.bluez_agent and client.bluez_default and client.visible_left() > 0
    assert await client.end_visible() is True
  asyncio.run(run())


def test_a_failed_raise_for_a_pairing_from_here_is_put_back_by_retries(monkeypatch):
  monkeypatch.setattr(bluez, 'RETRY_S', 0.01)

  async def run():
    client = Fake()
    client.fail_set[('Pairable', True)] = TimeoutError()               # applied, reply lost
    client.refuse_set[('Pairable', False)] = Refused('org.bluez.Error.Busy')   # the first put-back refused
    try:
      await client.start_pair(PHONE_MAC)
      raise AssertionError('should fail')
    except TimeoutError:
      pass
    assert client.adapter['Pairable'] is True and client.pair_task is None
    await until(lambda: client.adapter['Pairable'] is False and client.pairable_restore is None)
  asyncio.run(run())


def test_a_passkey_from_an_earlier_window_is_not_shown_in_a_later_one():
  async def run():
    client = Fake()
    await client.set_visible(True)
    looking = client.hold[(STRANGER, 'GetAll')] = asyncio.Event()
    display = asyncio.create_task(client.agent_reply(agent_call('DisplayPasskey', STRANGER, 42, 0, signature='ouq')))
    await asyncio.sleep(0.01)
    await client.end_visible()
    del client.hold[(STRANGER, 'GetAll')]
    await client.set_visible(True)
    looking.set()
    await display
    assert client.prompt is None and reply_kind(client) == 'org.bluez.Error.Rejected'
    await client.end_visible()
  asyncio.run(run())


def test_the_default_bluez_name_becomes_the_commas_before_a_phone_can_see_it(monkeypatch):
  monkeypatch.setattr(bluez.socket, 'gethostname', lambda: 'comma-2f81e08')

  async def run():
    client = Fake()
    client.adapter['Alias'] = 'BlueZ 5.72'
    await client.set_visible(True)
    assert client.adapter['Alias'] == 'comma-2f81e08'
    assert (await client.snapshot())['adapters'][0]['name'] == 'comma-2f81e08'
    writes = [name for _, method, name in client.calls if method == 'Set']
    assert writes.index('Alias') < writes.index('Pairable') < writes.index('Discoverable')
    await client.close()
    # The scan here and Pair from the list: the phone's question names the comma too.
    client = Fake()
    client.adapter['Alias'] = 'BlueZ 5.72'
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.adapter['Alias'] == 'comma-2f81e08' and client.pair['state'] == 'paired'
    names = [name or method for _, method, name in client.calls]
    assert names.index('Alias') < names.index('Pair')
    await client.close()
  asyncio.run(run())


def test_a_chosen_name_or_an_unknown_host_name_changes_nothing(monkeypatch):
  async def run(alias, host):
    monkeypatch.setattr(bluez.socket, 'gethostname', lambda: host)
    client = Fake()
    client.adapter['Alias'] = alias
    await client.set_visible(True)
    assert client.adapter['Alias'] == alias and client.adapter['Discoverable']
    assert 'Alias' not in [name for _, method, name in client.calls if method == 'Set']
    await client.close()
  for alias, host in (('My car', 'comma-2f81e08'), ('comma-old', 'comma-2f81e08'), ('BlueZ Garage', 'comma-2f81e08'),
                      ('BlueZ 5.72 car', 'comma-2f81e08'), ('BlueZ 5.72', 'localhost')):
    asyncio.run(run(alias, host))


def test_a_refused_name_does_not_stop_the_window(monkeypatch):
  monkeypatch.setattr(bluez.socket, 'gethostname', lambda: 'comma-2f81e08')

  async def run():
    client = Fake()
    client.adapter['Alias'] = 'BlueZ 5.72'
    client.refuse_set[('Alias', 'comma-2f81e08')] = Refused('org.bluez.Error.Failed')
    await client.set_visible(True)
    assert client.adapter['Alias'] == 'BlueZ 5.72' and client.adapter['Discoverable'] and client.window_open()
    await client.close()
  asyncio.run(run())


def test_an_unreadable_host_name_does_not_stop_the_window_or_a_pairing(monkeypatch):
  def unreadable():
    raise OSError('no host name')
  monkeypatch.setattr(bluez.socket, 'gethostname', unreadable)

  async def run():
    client = Fake()
    client.adapter['Alias'] = 'BlueZ 5.72'
    await client.set_visible(True)
    assert client.window_open() and client.adapter['Discoverable']
    await client.start_pair(PHONE_MAC)
    await client.pair_task
    assert client.pair['state'] == 'paired' and client.adapter['Alias'] == 'BlueZ 5.72'
    await client.close()
  asyncio.run(run())


def test_an_adapter_already_discoverable_has_its_timer_restarted():
  async def run():
    client = Fake(discoverable=True)
    await client.set_visible(True)
    writes = [value for at, method, value in client.calls if method == 'Set' and value == 'Discoverable']
    sets = [call for call in client.calls if call[1] == 'Set' and call[2] == 'Discoverable']
    assert len(writes) == 2 == len(sets), 'off, then on again'
    assert client.adapter['Discoverable'] is True
    await client.end_visible()
    assert client.adapter['Discoverable'] is True, 'it was on before'
  asyncio.run(run())


def test_a_pairing_from_here_gives_back_the_agent_it_may_have_made_the_default():
  async def run():
    client = RealAgent()
    await client.start_pair(PHONE_MAC)
    assert client.bluez_default, 'the first agent became the default by itself'
    await client.pair_task
    assert not client.bluez_agent and not client.agent_registered, 'else it would turn every later request down'
  asyncio.run(run())


def test_a_failed_start_also_gives_back_the_agent():
  async def run():
    client = RealAgent()
    client.refuse_set[('Pairable', True)] = Refused('org.bluez.Error.Failed')
    try:
      await client.start_pair(PHONE_MAC)
      raise AssertionError('should fail')
    except Refused:
      pass
    assert not client.bluez_agent and not client.agent_registered
  asyncio.run(run())


def test_a_discoverable_that_was_on_is_switched_on_again_when_the_restart_fails_halfway():
  async def run():
    client = Fake(discoverable=True)
    client.refuse_set[('Discoverable', True)] = Refused('org.bluez.Error.Busy')   # the off applied, the on refused
    try:
      await client.set_visible(True)
      raise AssertionError('should fail')
    except Refused:
      pass
    assert client.adapter['Discoverable'] is True and client.discoverable_restore is None
  asyncio.run(run())


def test_a_phones_passkey_is_not_shown_once_a_pairing_with_that_phone_started_here():
  async def run():
    client = Fake()
    await client.set_visible(True)
    looking = client.hold[(PHONE, 'GetAll')] = asyncio.Event()
    display = asyncio.create_task(client.agent_reply(agent_call('DisplayPasskey', PHONE, 42, 0, signature='ouq')))
    await asyncio.sleep(0.01)
    del client.hold[(PHONE, 'GetAll')]
    await client.start_pair(PHONE_MAC)   # the same phone becomes the target
    looking.set()
    await display
    assert reply_kind(client) == 'org.bluez.Error.Rejected'
    assert client.prompt is None or client.prompt.get('value') != '000042'
    await client.pair_task
  asyncio.run(run())
