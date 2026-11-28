import multiprocessing
from types import SimpleNamespace

from openpilot.system.manager import process_config as pc

CAR = SimpleNamespace(notCar=False)


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    return bool(self.values.get(key, False))


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


def fresh_switch(monkeypatch):
  clock = Clock()
  switch = pc._SwitchWhenDisengaged("Rc2RemoteControl", clock=clock)
  monkeypatch.setattr(pc, "rc2_drive", switch)
  return switch, clock


def procs(started, params):
  return {
    "controlsd": pc.not_joystick(started, params, CAR),
    "joystickd": pc.joystick(started, params, CAR),
    "rc2_joystick": pc.rc2_receiver(started, params, CAR),
    "joystick": pc.gamepad_joystick(started, params, CAR),
  }


OPENPILOT = {"controlsd": True, "joystickd": False, "rc2_joystick": False, "joystick": False}
RC2 = {"controlsd": False, "joystickd": True, "rc2_joystick": True, "joystick": False}
OFF = {"controlsd": False, "joystickd": False, "rc2_joystick": False, "joystick": False}


def test_off_by_default(monkeypatch):
  fresh_switch(monkeypatch)
  params = FakeParams()
  assert procs(False, params) == OFF
  assert procs(True, params) == OPENPILOT


def test_switch_on_before_ignition_starts_the_drive_in_rc2_mode(monkeypatch):
  switch, _ = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  switch.note_engaged(False)
  # offroad: only the receiver, so the RC 2 screen can show the comma
  assert procs(False, params) == {**OFF, "rc2_joystick": True}
  switch.note_engaged(True)  # selfdrived not up yet right after ignition counts as engaged
  assert procs(True, params) == RC2


def test_switch_flipped_while_disengaged_applies_after_a_second(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(False)
  assert procs(True, params) == OPENPILOT
  params.values["Rc2RemoteControl"] = True
  clock.t += 0.5
  assert procs(True, params)["controlsd"]  # not settled yet
  clock.t += 0.6
  assert procs(True, params) == RC2
  params.values["Rc2RemoteControl"] = False
  assert procs(True, params) == OPENPILOT  # still disengaged, so back at once


def test_switch_flipped_while_engaged_waits_for_disengage(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(True)
  assert procs(True, params) == OPENPILOT
  params.values["Rc2RemoteControl"] = True
  clock.t += 30
  assert procs(True, params) == {**OPENPILOT, "rc2_joystick": True}  # receiver up, controls untouched
  switch.note_engaged(False)
  clock.t += 0.9
  assert procs(True, params)["controlsd"]
  clock.t += 0.2
  assert procs(True, params) == RC2

  # and the other way: switched off while driving the RC 2 engaged keeps joystickd until disengaged
  switch.note_engaged(True)
  params.values["Rc2RemoteControl"] = False
  clock.t += 30
  assert procs(True, params) == RC2
  switch.note_engaged(False)
  clock.t += 1.1
  assert procs(True, params) == OPENPILOT


def test_a_brief_disengage_does_not_switch(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  switch.note_engaged(True)
  procs(True, params)
  switch.note_engaged(False)
  clock.t += 0.5
  switch.note_engaged(True)  # re-engaged within the settle time
  clock.t += 5
  assert procs(True, params)["controlsd"]


def test_without_engagement_reports_a_mid_drive_change_waits_for_ignition(monkeypatch):
  _, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  assert procs(True, params) == OPENPILOT
  params.values["Rc2RemoteControl"] = True
  clock.t += 60
  assert procs(True, params)["controlsd"]
  assert procs(False, params)["rc2_joystick"]
  assert procs(True, params) == RC2


def test_gamepad_joystick_debug_mode_unchanged_and_never_two_publishers(monkeypatch):
  fresh_switch(monkeypatch)
  params = FakeParams(JoystickDebugMode=True)
  assert procs(True, params) == {"controlsd": False, "joystickd": True, "rc2_joystick": False, "joystick": True}
  params.values["Rc2RemoteControl"] = True
  both = procs(True, params)
  assert both["rc2_joystick"] and not both["joystick"]


def factory(name):
  """The multiprocessing Process class managed_processes[name] would start with now (as PythonProcess.start picks)."""
  p = pc.managed_processes[name]
  return multiprocessing.get_context('spawn').Process if callable(p.spawn) and p.spawn() else p.process_factory


def is_spawn(cls):
  return cls is multiprocessing.get_context('spawn').Process


def test_a_switch_mid_drive_spawns_the_swapped_in_processes(monkeypatch):
  # 2026-11-29: forking joystickd from the manager mid-drive left the manager spinning in the kernel with no child,
  # so card lost carControl and the GM ECM faulted cruise and LKAS until the comma was rebooted
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(False)
  assert procs(True, params) == OPENPILOT
  assert not switch.switched_onroad and not is_spawn(factory("controlsd"))  # ignition start keeps fork
  assert is_spawn(factory("joystickd")) and is_spawn(factory("rc2_joystick"))

  params.values["Rc2RemoteControl"] = True
  clock.t += 1.1
  assert procs(True, params) == RC2 and switch.switched_onroad
  params.values["Rc2RemoteControl"] = False
  assert procs(True, params) == OPENPILOT
  assert is_spawn(factory("controlsd"))  # back to controlsd in the same drive: spawned too

  assert procs(False, params) == OFF and not switch.switched_onroad  # next drive forks controlsd again
  assert not is_spawn(factory("controlsd"))


def test_a_switch_before_ignition_does_not_count_as_mid_drive(monkeypatch):
  switch, _ = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  procs(False, params)
  switch.note_engaged(True)
  assert procs(True, params) == RC2 and not switch.switched_onroad


class FakeSM(dict):
  def __init__(self, enabled=False, sd_alive=True, cc_alive=True, **cc):
    super().__init__(selfdriveState=SimpleNamespace(enabled=enabled),
                     carControl=SimpleNamespace(**{"enabled": False, "latActive": False, "longActive": False, **cc}))
    self.alive = {"selfdriveState": sd_alive, "carControl": cc_alive}


def test_controls_engaged_counts_always_lateral_steering():
  assert not pc.controls_engaged(FakeSM())
  assert pc.controls_engaged(FakeSM(enabled=True))
  assert pc.controls_engaged(FakeSM(latActive=True))   # AlwaysLateral steering with openpilot disengaged
  assert pc.controls_engaged(FakeSM(longActive=True))
  assert pc.controls_engaged(FakeSM(sd_alive=False))   # selfdrived not up yet
  # a stale carControl (the swap gap itself) does not hold the switch back
  assert not pc.controls_engaged(FakeSM(cc_alive=False, latActive=True))


def test_always_lateral_steering_holds_the_swap_until_it_stops(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  steering = FakeSM(latActive=True)
  switch.note_engaged(pc.controls_engaged(steering))
  procs(True, FakeParams())
  clock.t += 30
  switch.note_engaged(pc.controls_engaged(steering))
  assert procs(True, params)["controlsd"]
  switch.note_engaged(pc.controls_engaged(FakeSM()))   # e.g. shifted to park
  clock.t += 1.1
  assert procs(True, params) == RC2
