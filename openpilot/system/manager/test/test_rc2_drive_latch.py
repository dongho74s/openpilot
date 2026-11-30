import multiprocessing
from types import SimpleNamespace

from openpilot.system.manager import process_config as pc

CAR = SimpleNamespace(notCar=False)
PREPARE = pc._SwitchWhenDisengaged.PREPARE_S + 0.05  # one more manager loop (2 Hz in the car)


class FakeParams:
  def __init__(self, **values):
    self.values = values
    self.writes = []

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value):
    self.values[key] = value
    self.writes.append((key, value))


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


def fresh_switch(monkeypatch):
  clock = Clock()
  switch = pc._SwitchWhenDisengaged("Rc2RemoteControl", swap_key="Rc2ControlsSwap", clock=clock)
  monkeypatch.setattr(pc, "rc2_drive", switch)
  return switch, clock


def procs(started, params):
  """One manager loop: rc2_drive.update(), then every predicate that reads it, in managed_processes order."""
  pc.rc2_drive.update(started, params, CAR)
  return {
    "controlsd": pc.not_joystick(started, params, CAR),
    "joystickd": pc.joystick(started, params, CAR),
    "rc2_joystick": pc.rc2_receiver(started, params, CAR),
    "joystick": pc.gamepad_joystick(started, params, CAR),
  }


def swapping(params):
  return params.get_bool("Rc2ControlsSwap")


OPENPILOT = {"controlsd": True, "joystickd": False, "rc2_joystick": False, "joystick": False}
RC2 = {"controlsd": False, "joystickd": True, "rc2_joystick": True, "joystick": False}
OFF = {"controlsd": False, "joystickd": False, "rc2_joystick": False, "joystick": False}


def test_off_by_default(monkeypatch):
  fresh_switch(monkeypatch)
  params = FakeParams()
  assert procs(False, params) == OFF
  assert procs(True, params) == OPENPILOT
  assert not swapping(params)


def test_switch_on_before_ignition_starts_the_drive_in_rc2_mode(monkeypatch):
  switch, _ = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  switch.note_engaged(False)
  # offroad: only the receiver, so the RC 2 screen can show the comma
  assert procs(False, params) == {**OFF, "rc2_joystick": True}
  switch.note_engaged(True)  # selfdrived not up yet right after ignition counts as engaged
  assert procs(True, params) == RC2
  assert not swapping(params) and not switch.switched_onroad  # no handshake at ignition


def test_switch_flipped_while_disengaged_flags_card_then_swaps(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(False)
  assert procs(True, params) == OPENPILOT
  params.values["Rc2RemoteControl"] = True
  clock.t += 0.5
  assert procs(True, params) == {**OPENPILOT, "rc2_joystick": True} and not swapping(params)  # not settled
  clock.t += 0.6
  assert procs(True, params)["controlsd"] and swapping(params)  # prepare: card stops actuating first
  clock.t += PREPARE
  assert procs(True, params) == RC2 and swapping(params) and switch.switched_onroad
  # joystickd answers: flag cleared
  switch.note_controls(True, True)
  clock.t += 0.5
  procs(True, params)
  assert not swapping(params)

  params.values["Rc2RemoteControl"] = False
  assert procs(True, params) == RC2 and swapping(params)  # still disengaged: prepare at once
  clock.t += PREPARE
  assert procs(True, params) == OPENPILOT
  switch.note_controls(True, False)
  procs(True, params)
  assert not swapping(params)


def test_the_flag_holds_until_the_new_process_answers(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams(Rc2RemoteControl=True)
  switch.note_engaged(False)
  switch.note_controls(True, False)  # controlsd running
  procs(True, FakeParams())
  clock.t += 1.1
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == RC2
  # the old controlsd may publish a last frame or two: not the new mode, so the flag stays
  procs(True, params)
  assert swapping(params)
  switch.note_controls(False, False)  # gap
  clock.t += 3
  procs(True, params)
  assert swapping(params)
  clock.t += pc._SwitchWhenDisengaged.SWAP_TIMEOUT_S
  procs(True, params)
  assert not swapping(params)  # bounded


def test_re_engaging_or_flipping_back_while_preparing_cancels(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(False)
  procs(True, params)
  params.values["Rc2RemoteControl"] = True
  clock.t += 1.1
  procs(True, params)
  assert swapping(params)
  switch.note_engaged(True)  # e.g. AlwaysLateral steering again
  clock.t += PREPARE
  assert procs(True, params)["controlsd"] and not swapping(params)

  switch.note_engaged(False)
  clock.t += 1.1
  procs(True, params)
  assert swapping(params)
  params.values["Rc2RemoteControl"] = False
  clock.t += PREPARE
  assert procs(True, params) == OPENPILOT and not swapping(params) and not switch.switched_onroad


def test_flipping_back_during_the_gap_keeps_the_flag_through_the_second_swap(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(False)
  switch.note_controls(True, False)
  procs(True, params)
  params.values["Rc2RemoteControl"] = True
  clock.t += 1.1
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == RC2
  switch.note_controls(False, False)          # joystickd still importing
  params.values["Rc2RemoteControl"] = False   # flipped back at once
  clock.t += 0.05
  procs(True, params)
  assert swapping(params)
  clock.t += PREPARE
  assert procs(True, params) == OPENPILOT and swapping(params)
  switch.note_controls(True, False)           # controlsd answers
  procs(True, params)
  assert not swapping(params)
  assert params.writes == [("Rc2ControlsSwap", False), ("Rc2ControlsSwap", True), ("Rc2ControlsSwap", False)]


def test_switch_flipped_while_engaged_waits_for_disengage(monkeypatch):
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams()
  switch.note_engaged(True)
  assert procs(True, params) == OPENPILOT
  params.values["Rc2RemoteControl"] = True
  clock.t += 30
  assert procs(True, params) == {**OPENPILOT, "rc2_joystick": True}  # receiver up, controls untouched
  assert not swapping(params)
  switch.note_engaged(False)
  clock.t += 0.9
  assert procs(True, params)["controlsd"]
  clock.t += 0.2
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == RC2

  # and the other way: switched off while driving the RC 2 engaged keeps joystickd until disengaged
  switch.note_engaged(True)
  params.values["Rc2RemoteControl"] = False
  clock.t += 30
  assert procs(True, params) == RC2
  switch.note_engaged(False)
  clock.t += 1.1
  procs(True, params)
  clock.t += PREPARE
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
  assert procs(True, params)["controlsd"] and not swapping(params)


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
  switch, clock = fresh_switch(monkeypatch)
  params = FakeParams(JoystickDebugMode=True)
  assert procs(True, params) == {"controlsd": False, "joystickd": True, "rc2_joystick": False, "joystick": True}
  params.values["Rc2RemoteControl"] = True
  both = procs(True, params)
  assert both["rc2_joystick"] and not both["joystick"]
  # joystickd runs either way, so the switch needs no handshake with card
  switch.note_engaged(False)
  clock.t += 1.1
  procs(True, params)
  assert switch.value and not swapping(params)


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
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == RC2 and switch.switched_onroad
  params.values["Rc2RemoteControl"] = False
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == OPENPILOT
  assert is_spawn(factory("controlsd"))  # back to controlsd in the same drive: spawned too

  assert procs(False, params) == OFF and not switch.switched_onroad and not swapping(params)
  assert not is_spawn(factory("controlsd"))  # next drive forks controlsd again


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
  assert procs(True, params)["controlsd"] and not swapping(params)
  switch.note_engaged(pc.controls_engaged(FakeSM()))   # e.g. shifted to park
  clock.t += 1.1
  procs(True, params)
  clock.t += PREPARE
  assert procs(True, params) == RC2


def test_a_slow_flag_write_never_splits_one_ensure_running(monkeypatch):
  # Codex review: the predicates used to advance the switch themselves, so a 250 ms Params write between the controlsd
  # and joystickd predicates could keep controlsd and start joystickd in the same loop
  from openpilot.system.manager import process
  switch, clock = fresh_switch(monkeypatch)

  class SlowParams(FakeParams):
    def put_bool(self, key, value):
      clock.t += 0.25
      super().put_bool(key, value)

  class Worker:
    enabled, restart_if_crash = True, False
    def __init__(self, name, predicate, running):
      self.name, self.should_run = name, predicate
      self.proc = SimpleNamespace(exitcode=None, is_alive=lambda: True) if running else None
    def start(self):
      trace.append(("start", self.name))
    def stop(self, **kw):
      trace.append(("stop", self.name))

  monkeypatch.setattr(process, "flush_crash_reports", lambda: None)
  params = SlowParams()
  switch.note_engaged(False)
  switch.update(True, params, CAR)
  for want, before in ((True, "controlsd"), (False, "joystickd")):
    params.values["Rc2RemoteControl"] = want
    clock.t += 1.1
    for _ in range(4):  # prepare, then swap on a later loop
      trace = []
      switch.update(True, params, CAR)
      workers = [Worker("controlsd", pc.not_joystick, before == "controlsd"),
                 Worker("joystickd", pc.joystick, before == "joystickd")]
      running = process.ensure_running(workers, True, params=params, CP=CAR)
      assert len(running) == 1, trace  # exactly one controls process wanted in every loop
      clock.t += 0.5
    switch.note_controls(True, want)
    switch.update(True, params, CAR)
    assert switch.value == want and not swapping(params)
