import asyncio
import json
from pathlib import Path
from types import SimpleNamespace
import time

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.selfdrive.carrot.server.features import obd_devices as api

oc, bt = api.oc, api.bluetooth
A, B, C, D, E = (f"02:00:00:00:00:0{i}" for i in range(1, 6))
URL = "/api/obd/device"


class Radio:
  def __init__(self):
    self.devices = [{"address": A, "name": "Android-Vlink", "rssi": -53},
                    {"address": B, "name": "iCar Pro", "rssi": -74}]
    self.scans = 0

  async def scan_snapshot(self, duration):
    self.scans += 1
    return await self.snapshot()

  async def snapshot(self):
    return {"devices": self.devices}


@pytest.fixture
def rig(tmp_path, monkeypatch):
  for key in ("ADDRESS_PATH", "STATUS_PATH", "LIT_PATH", "TURN_PATH", "SHOW_PATH"):
    monkeypatch.setattr(oc, key, str(tmp_path / key))
  monkeypatch.setattr(api, "SCAN_SECONDS", 0)
  monkeypatch.setattr(bt, "RUNTIME", tmp_path)
  params = {"CarName": oc.TRAVERSE.encode(), "ObdControl": True, "IsEngaged": False}
  app = web.Application()
  app["params"] = SimpleNamespace(get=params.get, get_bool=params.get)
  app[bt.CLIENT], app[bt.LOCK] = Radio(), asyncio.Lock()
  api.register(app)
  calls = []

  def connect(mac):
    calls.append(mac)
    return SimpleNamespace(close=lambda: calls.append("close"))

  monkeypatch.setattr(oc, "rfcomm_connect", connect)
  ble_calls, ble_ok = [], set()

  def ble(mac):   # a BLE GATT link: answers only for addresses in ble_ok
    ble_calls.append(mac)
    if mac not in ble_ok:
      raise OSError("BLE dongle not found nearby")
    return SimpleNamespace(close=lambda: ble_calls.append("close"))

  monkeypatch.setattr(oc, "ble_connect", ble)

  def runtime(age=0, stationary=True, started=True):
    (tmp_path / "status.json").write_text(json.dumps({"time": time.monotonic() - age, "stationary": stationary, "started": started}))

  def heartbeat(mac, age):
    Path(oc.STATUS_PATH).write_text(json.dumps({"dongle": mac, "mono": time.monotonic() - age, "connected": True}))

  runtime()
  return SimpleNamespace(heartbeat=heartbeat, app=app, params=params, calls=calls, runtime=runtime, radio=app[bt.CLIENT],
                         ble_calls=ble_calls, ble_ok=ble_ok,
                         saved=Path(oc.ADDRESS_PATH), meta=Path(oc.ADDRESS_PATH + ".json"))


async def post(client, op, expected=None, **kw):
  r = await client.post(f"{URL}/{op}", json=dict(expected=expected, **kw))
  result = await r.json()
  assert result["ok"] == (r.status == 200)
  return result


def scenario(fn):
  def run(rig):
    async def session():
      async with TestClient(TestServer(rig.app)) as client:
        await fn(rig, client)
    asyncio.run(session())
  return run


@scenario
async def test_flow(rig, client):
  assert (await (await client.get(URL)).json())["state"] == "unregistered"
  # Not filtered by name (any adapter answering the ELM327 commands at registration is fine): a phone, a remembered
  # device that was not heard (no RSSI) and a bad address are left out; named devices come first.
  rig.radio.devices.extend([{"address": C, "name": C.replace(":", "-").lower(), "rssi": -70},   # BlueZ Alias of no name
                            {"address": D, "name": "OBDII", "rssi": -60},
                            {"address": E, "name": "Galaxy", "phone": True, "rssi": -30}, {"address": E, "name": "Vgate"},
                            {"address": "bogus", "name": "Vgate", "rssi": -42}])
  assert (await post(client, "register", address=A))["error"] == "expired"
  assert (await post(client, "scan"))["devices"] == [{"address": A, "name": "Android-Vlink"}, {"address": B, "name": "iCar Pro"},
                                                     {"address": D, "name": "OBDII"}, {"address": C, "name": ""}]
  assert not rig.calls and not rig.saved.exists()
  assert (await post(client, "register", address=B, name="spoofed"))["ok"]
  assert rig.calls == [B, "close"] and rig.saved.read_text().strip() == B
  assert (await (await client.get(URL)).json())["registered"] == {"address": B, "name": "iCar Pro", "transport": "classic"}
  assert (await post(client, "forget", A))["error"] == "changed"
  assert (await post(client, "reconnect", B, address=A))["ok"]
  assert rig.calls == [B, "close", B, "close"]
  assert (await post(client, "forget", B))["ok"]
  assert not rig.saved.exists() and not rig.meta.exists()
  assert (await post(client, "register", address=B))["error"] == "expired"


@scenario
async def test_legacy_status_is_read_only_and_must_match_a_live_heartbeat(rig, client):
  rig.saved.write_text(A.lower())
  for addr, age, state in ((A, 0, "connected"), (B, 0, "disconnected"), (A, 10, "disconnected"), (A, -2, "disconnected")):
    rig.heartbeat(addr, age)
    data = await (await client.get(URL)).json()
    assert data["state"] == state and data["registered"] == {"address": A, "name": "Android-Vlink", "transport": "classic"}
  assert rig.saved.read_text() == A.lower() and not rig.meta.exists() and not rig.calls and not rig.radio.scans
  rig.runtime(started=False)
  assert (await (await client.get(URL)).json())["state"] == "standby"
  rig.params["ObdControl"] = False
  assert (await (await client.get(URL)).json())["state"] == "disabled"
  assert (await post(client, "reconnect", A))["error"] == "disabled"
  assert (await post(client, "forget", A))["ok"]


@scenario
async def test_expired_scan_failure_or_movement_keeps_previous_registration(rig, client):
  rig.saved.write_text(A)
  await post(client, "scan", A)
  rig.app[api.DISCOVERY].expires = 0
  assert (await post(client, "register", A, address=B))["error"] == "expired"
  assert not rig.calls
  await post(client, "scan", A)
  with pytest.MonkeyPatch.context() as patch:
    def fail(_):
      raise OSError("adapter busy")
    patch.setattr(oc, "rfcomm_connect", fail)
    assert (await post(client, "register", A, address=B))["error"] == "probe"
    patch.setattr(oc, "rfcomm_connect", lambda _: SimpleNamespace(close=lambda: rig.runtime(stationary=False)))
    assert (await post(client, "register", A, address=B))["error"] == "stationary"
  assert rig.saved.read_text() == A and not rig.meta.exists()


@scenario
async def test_no_writes_during_control_or_recovery(rig, client):
  rig.saved.write_text(A)
  with oc.dongle_lock(oc.ADDRESS_PATH, exclusive=False):
    for op in ("forget", "reconnect"):
      assert (await post(client, op, A))["error"] == "inUse"
  for marker in (oc.LIT_PATH, oc.TURN_PATH, oc.SHOW_PATH):
    await asyncio.to_thread(Path(marker).touch)
    assert (await post(client, "forget", A))["error"] == "releasing"
    await asyncio.to_thread(Path(marker).unlink)
  assert not rig.calls and rig.saved.read_text() == A


@scenario
async def test_guards(rig, client):
  for headers in ({"Origin": "https://example.invalid"}, {"Sec-Fetch-Site": "cross-site"}):
    assert (await client.post(URL + "/scan", json={}, headers=headers)).status == 403
  assert (await client.post(URL + "/scan", data="{}")).status == 415
  assert (await client.post(URL + "/scan", json={})).status == 400
  assert (await client.post(URL + "/scan", json={"expected": "x"*1024})).status == 400
  async with rig.app[bt.LOCK]:
    assert (await post(client, "scan"))["error"] == "busy"
  rig.runtime(age=3)
  assert (await post(client, "scan"))["error"] == "stationary"
  rig.runtime()
  rig.params["IsEngaged"] = True
  assert (await post(client, "scan"))["error"] == "stationary"
  rig.params.update(IsEngaged=False, CarName="HYUNDAI_IONIQ_5")
  assert (await post(client, "scan"))["error"] == "unsupported"
  assert not rig.radio.scans and not rig.calls


@scenario
async def test_a_single_result_never_connects_by_itself_and_failed_rescan_invalidates_it(rig, client):
  rig.radio.devices.pop()
  assert len((await post(client, "scan"))["devices"]) == 1
  assert not rig.calls and not rig.saved.exists()

  async def no_radio(duration):
    raise OSError("adapter off")

  rig.radio.scan_snapshot = no_radio
  assert (await post(client, "scan"))["error"] == "bluetooth"
  assert (await post(client, "register", address=A))["error"] == "expired"
  assert not rig.calls and not rig.saved.exists()


@scenario
async def test_changed_selection_during_confirmation_is_not_overwritten(rig, client):
  assert (await post(client, "scan"))["ok"]
  rig.saved.write_text(A)
  assert (await post(client, "register", address=B))["error"] == "changed"
  assert not rig.calls and rig.saved.read_text() == A


@scenario
async def test_discovery_shows_a_legacy_name_without_changing_registration(rig, client):
  rig.saved.write_text(A)
  devices, rig.radio.devices = rig.radio.devices, []
  assert (await (await client.get(URL)).json())["registered"]["name"] == ""
  rig.radio.devices = devices[:1]
  assert (await post(client, "scan", A))["devices"] == [{"address": A, "name": "Android-Vlink"}]
  assert (await (await client.get(URL)).json())["registered"]["name"] == "Android-Vlink"
  assert not rig.calls and rig.saved.read_text() == A and not rig.meta.exists()


def test_discovery_stops_before_return_even_if_snapshot_fails():
  async def run():
    commands = []
    radio = bt.Bluez()

    async def path():
      return "/mock"

    async def call(path, interface, method):
      commands.append(method)

    async def fail():
      raise OSError("no adapter")

    radio.adapter_path, radio.call, radio.snapshot = path, call, fail
    with pytest.raises(OSError):
      await radio.scan_snapshot(0)
    assert commands == ["StartDiscovery", "StopDiscovery"]
    radio.scan_task = asyncio.current_task()
    with pytest.raises(BlockingIOError):
      await radio.scan_snapshot(0)
    assert len(commands) == 2

  asyncio.run(run())


@scenario
async def test_every_gm_car_can_register_a_scanner(rig, client):
  rig.params["CarName"] = "CHEVROLET_BOLT_EUV"
  assert (await (await client.get(URL)).json())["supported"]
  assert (await post(client, "scan"))["devices"]
  assert (await post(client, "register", address=A))["ok"]
  assert rig.saved.read_text().strip() == A


@scenario
async def test_a_device_that_does_not_answer_the_elm327_commands_is_not_registered(rig, client):
  def not_elm(mac):
    rig.calls.append(mac)
    raise OSError("not an ELM327: ['?']")
  api.oc.rfcomm_connect = not_elm
  assert (await post(client, "scan"))["devices"]
  assert (await post(client, "register", address=B))["error"] == "probe"
  assert not rig.saved.exists() and not rig.meta.exists() and rig.calls == [B]


@scenario
async def test_a_ble_dongle_is_probed_over_ble_first_and_remembered_as_ble(rig, client):
  rig.radio.devices.append({"address": C, "name": "IOS-Vlink", "rssi": -50, "classic": False})   # no Class of Device
  rig.ble_ok.add(C)
  assert {"address": C, "name": "IOS-Vlink"} in (await post(client, "scan"))["devices"]
  assert (await post(client, "register", address=C))["ok"]
  assert rig.ble_calls == [C, "close"] and not rig.calls                 # never tried RFCOMM first
  assert json.loads(rig.meta.read_text()) == {"address": C, "name": "IOS-Vlink", "transport": "ble", "transports": {C: "ble"}}
  assert (await (await client.get(URL)).json())["registered"] == {"address": C, "name": "IOS-Vlink", "transport": "ble"}
  # reconnect goes the saved way first
  assert (await post(client, "reconnect", C))["ok"]
  assert rig.ble_calls == [C, "close", C, "close"] and not rig.calls


@scenario
async def test_a_classic_looking_device_that_only_answers_over_ble_registers_as_ble(rig, client):
  rig.radio.devices.append({"address": C, "name": "OBDII", "rssi": -50, "classic": True})

  def no_rfcomm(mac):
    rig.calls.append(mac)
    raise OSError("Host is down")
  api.oc.rfcomm_connect = no_rfcomm
  rig.ble_ok.add(C)
  await post(client, "scan")
  assert (await post(client, "register", address=C))["ok"]
  assert rig.calls == [C] and rig.ble_calls == [C, "close"]
  assert json.loads(rig.meta.read_text())["transport"] == "ble"


@scenario
async def test_a_reconnect_that_answers_the_other_way_updates_the_transport(rig, client):
  rig.saved.write_text(A + "\n")
  rig.meta.write_text(json.dumps({"address": A, "name": "Android-Vlink", "transport": "ble"}))
  assert (await post(client, "reconnect", A))["ok"]                    # BLE first (fails), then classic answers
  assert rig.ble_calls == [A] and rig.calls == [A, "close"]
  assert json.loads(rig.meta.read_text()) == {"address": A, "name": "Android-Vlink", "transport": "classic",
                                              "transports": {A: "classic"}}


@scenario
async def test_a_device_connected_to_the_comma_is_not_offered_unless_it_is_the_registered_one(rig, client):
  rig.saved.write_text(A + "\n")
  rig.radio.devices.extend([{"address": C, "name": "Navdy", "rssi": -40, "connected": True},
                            {"address": D, "name": "OBDII", "rssi": -60}])
  for d in rig.radio.devices:
    if d.get("address") == A:
      d["connected"] = True   # obd_control holds the registered dongle
  addresses = [d["address"] for d in (await post(client, "scan", A))["devices"]]
  assert C not in addresses and A in addresses and D in addresses


def test_a_probe_the_page_gave_up_on_saves_nothing(rig):
  cancelled = api.threading.Event()
  cancelled.set()
  with pytest.raises(api.Rejected, match="probe"):
    api.update(rig.app["params"], "register", None, B, "iCar Pro", cancelled=cancelled)
  assert rig.calls == [B, "close"] and not rig.saved.exists() and not rig.meta.exists()


def test_a_probe_past_the_deadline_saves_nothing(rig, monkeypatch):
  now = [1000.0]

  def slow(mac):
    rig.calls.append(mac)
    now[0] += api.PROBE_DEADLINE_S + 1
    return SimpleNamespace(close=lambda: rig.calls.append("close"))
  monkeypatch.setattr(oc, "rfcomm_connect", slow)
  with pytest.raises(api.Rejected, match="probe"):
    api.update(rig.app["params"], "register", None, B, "iCar Pro", clock=lambda: now[0])
  assert not rig.saved.exists() and not rig.meta.exists()


def test_the_deadline_counts_from_the_request_not_the_end_of_the_wait(rig, monkeypatch):
  # the request waited for obd_control to let go of the dongle until its deadline: no probe, nothing saved
  monkeypatch.setattr(oc, "rfcomm_connect", lambda mac: pytest.fail("probed after the deadline"))
  with pytest.raises(api.Rejected, match="probe"):
    api.update(rig.app["params"], "register", None, B, "iCar Pro", clock=lambda: 1000.0, deadline=1000.0)
  assert not rig.saved.exists() and not rig.meta.exists()


def test_a_replacement_cut_short_keeps_the_old_dongles_transport(rig, monkeypatch):
  rig.saved.write_text(C + "\n")
  rig.meta.write_text(json.dumps({"address": C, "name": "IOS-Vlink", "transport": "ble", "transports": {C: "ble"}}))

  def full(path, text):
    raise OSError(28, "No space left on device")
  monkeypatch.setattr(oc, "_write_file", full)
  with pytest.raises(OSError):
    api.update(rig.app["params"], "register", C, B, "iCar Pro")
  assert rig.saved.read_text().strip() == C                         # the address file still names the old one
  assert oc.saved_transport(oc.ADDRESS_PATH, C) == "ble"            # and it still connects over BLE
  assert oc.saved_transport(oc.ADDRESS_PATH, B) == "classic"


def test_forget_removes_the_address_before_the_meta(rig, monkeypatch):
  rig.saved.write_text(C + "\n")
  rig.meta.write_text(json.dumps({"address": C, "name": "IOS-Vlink", "transport": "ble"}))
  real_unlink = Path.unlink

  def broken(self, missing_ok=False):
    if self == rig.meta:
      raise OSError(5, "I/O error")
    return real_unlink(self, missing_ok=missing_ok)
  monkeypatch.setattr(Path, "unlink", broken)
  with pytest.raises(OSError):
    api.update(rig.app["params"], "forget", C, C, "")
  assert not rig.saved.exists()                                     # nothing registered, whatever the meta says
