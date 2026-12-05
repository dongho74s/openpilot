import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import ambient_toggle
from openpilot.selfdrive.navdy.ambient_dark import RELEASE_S
from openpilot.selfdrive.navdy.ambient_toggle import (AmbientToggle, CancelClicks, DoubleClick, echo_filter_required,
                                                      quiet_override)

FRAME = 0.01  # carState is 100 Hz
WALL = 1_765_000_000.0


def frames(presses, until, other=(), invalid=(), skip=()):
  """carState frames from 0 to `until`: presses are (start, end) cancel holds, other are times of another button."""
  edges = {}
  for start, end in presses:
    edges.setdefault(round(start / FRAME), []).append((True, True))
    edges.setdefault(round(end / FRAME), []).append((True, False))
  for t in other:
    edges.setdefault(round(t / FRAME), []).append((False, True))
  for i in range(round(until / FRAME) + 1):
    if any(a <= i * FRAME < b for a, b in skip):
      continue
    yield i * FRAME, edges.get(i, []), not any(abs(i * FRAME - t) < FRAME / 2 for t in invalid)


def clicks(presses, until=3.0, **kwargs):
  detector = DoubleClick()
  found = []
  for t, events, valid in frames(presses, until, **kwargs):
    if detector.feed(t, events, valid):
      found.append(round(t, 2))
  return found


def test_two_quick_short_presses_are_one_double_click_after_the_gap():
  assert clicks([(1.0, 1.1), (1.3, 1.4)]) == pytest.approx([1.9], abs=0.015)


@pytest.mark.parametrize('presses', [
  [(1.0, 1.1)],                                    # one press
  [(1.0, 1.1), (1.3, 1.4), (1.6, 1.7)],            # three quick presses (driver monitoring triple)
  [(1.0, 1.1), (1.3, 1.4), (1.6, 1.7), (1.9, 2.0)],  # four
  [(1.0, 1.1), (1.75, 1.85)],                      # second press too late
  [(1.0, 1.6), (1.7, 1.8)],                        # first press held too long (a long cancel)
  [(1.0, 1.1), (1.3, 1.9)],                        # second press held too long
  [(1.0, 1.1), (1.3, 2.9)],                        # second press still down near the end
])
def test_anything_but_exactly_two_short_quick_presses_is_nothing(presses):
  assert clicks(presses) == []


def test_a_third_press_after_the_gap_starts_a_new_run():
  assert clicks([(1.0, 1.1), (1.3, 1.4), (2.0, 2.1)]) == pytest.approx([1.9], abs=0.015)


def test_two_double_clicks_count_twice():
  assert clicks([(0.5, 0.6), (0.8, 0.9), (2.0, 2.1), (2.3, 2.4)]) == pytest.approx([1.4, 2.9], abs=0.015)


def test_another_wheel_button_in_between_cancels_it():
  assert clicks([(1.0, 1.1), (1.3, 1.4)], other=[1.2]) == []
  assert clicks([(1.0, 1.1), (1.3, 1.4)], other=[0.5]) == pytest.approx([1.9], abs=0.015)


@pytest.mark.parametrize('at', [1.0, 1.2, 1.3, 1.5, 1.9, 1.91])
def test_invalid_can_during_the_run_cancels_it(at):
  # 1.91 is the frame that would complete it (the first more than CLICK_GAP_S after 1.3): a third press could have
  # been lost there.
  assert clicks([(1.0, 1.1), (1.3, 1.4)]) == pytest.approx([1.91], abs=0.001)
  assert clicks([(1.0, 1.1), (1.3, 1.4)], invalid=[at]) == []


def test_invalid_can_after_it_completed_changes_nothing():
  assert clicks([(1.0, 1.1), (1.3, 1.4)], invalid=[1.92]) == pytest.approx([1.9], abs=0.015)


def test_missing_frames_cancel_the_run():
  assert clicks([(1.0, 1.1), (1.3, 1.4)], skip=[(1.15, 1.45)]) == []
  assert clicks([(1.0, 1.1), (1.3, 1.4)], skip=[(1.15, 1.18)]) == pytest.approx([1.9], abs=0.015)  # 0.04 s: no edge lost


def test_a_whole_tap_lost_in_a_gap_does_not_make_three_presses_two():
  # Three quick presses, the middle one entirely inside 0.2 s without frames (Codex review C3).
  assert clicks([(1.0, 1.05), (1.2, 1.25), (1.38, 1.43)]) == []
  assert clicks([(1.0, 1.05), (1.2, 1.25), (1.38, 1.43)], skip=[(1.13, 1.33)]) == []
  # Codex re-review: a 40 ms middle tap inside 80 ms without frames (over FRAME_GAP_S, so the run is dropped).
  assert clicks([(1.0, 1.04), (1.19, 1.23), (1.38, 1.42)]) == []
  assert clicks([(1.0, 1.04), (1.19, 1.23), (1.38, 1.42)], skip=[(1.17, 1.25)]) == []


def test_a_third_press_exactly_at_the_window_edge_still_cancels_it():
  # 1.98 - 1.38 is 0.6000000000000001 in floats (Codex re-review)
  assert clicks([(1.0, 1.1), (1.38, 1.48), (1.98, 2.08)]) == []
  assert clicks([(1.0, 1.1), (1.3, 1.4), (1.9, 2.0)]) == []


def test_a_press_released_on_its_own_frame_is_not_a_click():
  # GM's synthetic stock-long cancel (Trailblazer camera long) puts both edges in one carState (Codex re-review C1).
  assert clicks([(1.0, 1.0), (1.3, 1.4)]) == []                # synthetic, then one real tap
  assert clicks([(1.3, 1.4), (1.6, 1.6)]) == []                # one real tap, then synthetic
  assert clicks([(1.0, 1.0), (1.2, 1.3), (1.5, 1.6)]) == []    # synthetic and a real double click: three presses
  assert clicks([(0.2, 0.2), (1.2, 1.3), (1.5, 1.6)]) == pytest.approx([2.1], abs=0.015)  # long before: unrelated


@pytest.mark.parametrize('second', [(1.3, 2.0), (1.3, 1.45)])
def test_a_synthetic_cancel_while_the_button_is_held_spoils_the_run(second):
  # Codex re-review 3, C1: the synthetic pair arrives while the second real press is held. Its release must not end
  # that press (a long press would read as a short one), and the synthetic press counts as one of the run.
  assert clicks([(1.0, 1.08), second]) == ([] if second[1] == 2.0 else pytest.approx([1.9], abs=0.015))
  assert clicks([(1.0, 1.08), second, (1.4, 1.4)]) == []


def test_a_real_double_click_after_a_synthetic_cancel_still_counts():
  assert clicks([(0.2, 0.2), (1.0, 1.1), (1.3, 1.4)]) == pytest.approx([1.9], abs=0.015)


def test_a_held_button_seen_only_as_a_release_after_a_gap_does_not_start_a_run():
  detector = DoubleClick()
  detector.feed(1.0, [(True, True)])
  detector.feed(2.0, [])          # frame gap: whether the button is down is unknown now
  detector.feed(2.01, [(True, False)])
  assert detector.starts == [] and detector.down_at is None


def state(*buttons, t=0.0, can_valid=True, can_timeout=False, packets=1, can_t=None):
  return NS(buttonEvents=[NS(type=kind, pressed=pressed) for kind, pressed in buttons], canValid=can_valid,
            canTimeout=can_timeout,
            radarInput=NS(canPacketCount=packets, lastCanMonoTime=int(round((t if can_t is None else can_t) * 1e9))))


def feed_presses(listener, presses, until=3.0, requests=()):
  for t, events, valid in frames(presses, until):
    for request in requests:
      if abs(request - t) < FRAME / 2:
        listener.record_control(t, True)
    listener.feed(t, state(*(('cancel' if c else 'accelCruise', p) for c, p in events), t=t), valid, now=t + 0.02)


def test_listener_counts_double_clicks_once():
  listener = CancelClicks()
  feed_presses(listener, [(1.0, 1.1), (1.3, 1.4)])
  assert len(listener.take()) == 1
  assert listener.take() == []


def test_a_double_click_is_dated_by_its_first_press():
  listener = CancelClicks()
  feed_presses(listener, [(1.0, 1.1), (1.3, 1.4)])
  assert listener.take() == [pytest.approx(1.0)]


def test_a_double_click_begun_before_an_ignition_off_never_switches_the_next_drive():
  # Codex re-review 8: two taps released at 100.15 s, the ignition off at 100.2 s and on again (the new drive starts
  # at 100.3 s); the double click only completes at 100.71 s, inside the new drive, with valid CAN all along.
  listener = CancelClicks()
  edges = {round(99.90 / FRAME): (True, True), round(99.95 / FRAME): (True, False),
           round(100.10 / FRAME): (True, True), round(100.15 / FRAME): (True, False)}
  for i in range(round(99.5 / FRAME), round(100.8 / FRAME) + 1):
    t = i * FRAME
    event = edges.get(i)
    listener.feed(t, state(*([('cancel', event[1])] if event else []), t=t), True, now=t + 0.02)
  found = listener.take()
  assert found == [pytest.approx(99.9)]
  toggle = AmbientToggle()
  toggle.observe(onroad=True, drive=50_000_000_000, now=99.8)
  toggle.observe(onroad=False, now=100.2)
  toggle.observe(onroad=True, drive=100_300_000_000, now=100.4)
  toggle.observe(onroad=True, clicks=found, drive=100_300_000_000, now=100.8)
  assert not toggle.off and toggle.switches == 0 and toggle.update(**quiet()) == {'mode': 'auto'}


def test_openpilot_cancel_echoes_are_not_presses():
  listener = CancelClicks()
  feed_presses(listener, [(1.0, 1.1), (1.3, 1.4)], requests=[0.95, 1.25])
  assert listener.take() == []
  listener.filter_echoes = False  # Hyundai openpilot long: no filter, as in dm2d
  feed_presses(listener, [(1.0, 1.1), (1.3, 1.4)], requests=[0.95, 1.25])
  assert len(listener.take()) == 1


@pytest.mark.parametrize('can_valid,can_timeout', [(False, False), (True, True)])
def test_listener_ignores_runs_with_bad_can(can_valid, can_timeout):
  listener = CancelClicks()
  for t, events, _ in frames([(1.0, 1.1), (1.3, 1.4)], 3.0):
    bad = 1.25 <= t <= 1.35
    listener.feed(t, state(*(('cancel', p) for _, p in events), t=t, can_valid=can_valid or not bad,
                           can_timeout=can_timeout and bad), True, now=t)
  assert listener.take() == []


def test_listener_ignores_runs_with_frames_without_can():
  listener = CancelClicks()
  for t, events, _ in frames([(1.0, 1.1), (1.3, 1.4)], 3.0):
    listener.feed(t, state(*(('cancel', p) for _, p in events), t=t, packets=0 if 1.6 <= t <= 1.62 else 1), True, now=t)
  assert listener.take() == []


def test_listener_resets_on_a_can_stall_even_with_steady_frames():
  # carState kept coming, but its CAN data jumped 0.2 s: a burst shows only its newest button state.
  listener = CancelClicks()
  for t, events, _ in frames([(1.0, 1.1), (1.3, 1.4)], 3.0):
    listener.feed(t, state(*(('cancel', p) for _, p in events), t=t, can_t=t if t < 1.2 else t + 0.2), True, now=t)
  assert listener.take() == []
  listener = CancelClicks()
  for t, events, _ in frames([(1.0, 1.1), (1.3, 1.4)], 3.0):
    listener.feed(t, state(*(('cancel', p) for _, p in events), t=t), True, now=t)
  assert len(listener.take()) == 1


def test_listener_drops_stale_frames():
  listener = CancelClicks()
  for t, events, valid in frames([(1.0, 1.1), (1.3, 1.4)], 3.0):
    listener.feed(t, state(*(('cancel', p) for _, p in events), t=t), valid, now=t + (5.0 if 1.2 < t < 1.5 else 0.0))
  assert listener.take() == []


@pytest.mark.parametrize('brand,long,flags,required', [
  ('gm', True, 512, False),   # Traverse SDGM openpilot long: controlsd keeps cancel high while engaged, no CANCEL sent
  ('gm', True, 0, False),
  ('gm', True, 1, True),      # PEDAL_LONG cancels the stock cruise itself
  ('gm', True, 2, True),      # CC_LONG too while disengaged
  ('gm', False, 0, True),     # stock long: the camera gets CANCEL
  ('hyundai', True, 0, False),
  ('hyundai', False, 0, True),
  ('toyota', True, 0, True),
])
def test_echo_filter_only_where_the_car_can_send_cancel_itself(brand, long, flags, required):
  assert echo_filter_required(NS(brand=brand, openpilotLongitudinalControl=long, flags=flags)) is required
  assert echo_filter_required(None) is True


def test_a_trailblazer_synthetic_cancel_and_one_tap_switch_nothing():
  listener = CancelClicks()
  listener.filter_echoes = echo_filter_required(NS(brand='gm', openpilotLongitudinalControl=True, flags=0))
  assert not listener.filter_echoes
  feed_presses(listener, [(1.0, 1.0), (1.3, 1.4)])
  assert listener.take() == []


def test_engaged_gm_openpilot_long_counts_the_first_press():
  # controlsd's cancel level is high on every frame while engaged (Traverse log 00000285: 6000/6000 frames).
  def run(filter_echoes):
    listener = CancelClicks()
    listener.filter_echoes = filter_echoes
    feed_presses(listener, [(1.0, 1.1), (1.3, 1.4)], requests=[i / 100 for i in range(50, 105)])
    return len(listener.take())
  assert run(echo_filter_required(NS(brand='gm', openpilotLongitudinalControl=True, flags=512))) == 1
  assert run(True) == 0  # what the driver monitoring filter does there


def test_listener_thread_survives_a_missing_messaging(monkeypatch):
  listener = CancelClicks()
  monkeypatch.setattr(listener, '_listen', lambda: (_ for _ in ()).throw(RuntimeError('no msgq')))
  listener.start()
  listener.close()
  assert 'no msgq' in listener.error


def quiet(**kwargs):
  values = dict(now=100.0, wall=WALL, onroad=True, door_open=False, gear='drive', user_override=None)
  values.update(kwargs)
  return values


DRIVE = 5_000


def switched_off():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE)
  return toggle


def test_quiet_override_is_the_dark_off_with_its_own_id_and_overspeed_block():
  command = quiet_override(WALL)
  assert command['mode'] == 'manual' and command['blockOverspeed'] is True
  assert command['id'].startswith('carrot-quiet-') and command['id'] != quiet_override(WALL + 300)['id']
  assert command['zone1'] == command['zone2'] == {'enabled': False, 'brightness': 0}
  assert command['expiresAt'].endswith('Z')


def test_default_is_on_and_a_starting_bridge_releases_a_stale_off():
  toggle = AmbientToggle()
  assert toggle.update(**quiet()) == {'mode': 'auto'}
  assert not toggle.active
  assert toggle.update(**quiet(now=100.0 + RELEASE_S)) is None


def test_a_double_click_switches_off_and_another_back_on():
  toggle = switched_off()
  command = toggle.update(**quiet())
  assert toggle.active and command['blockOverspeed'] is True
  toggle.observe(onroad=True, clicks=1, drive=DRIVE)
  assert toggle.update(**quiet(now=101.0)) == {'mode': 'auto'}
  assert not toggle.active and toggle.state()['switches'] == 2


@pytest.mark.parametrize('change', [dict(gear='park'), dict(door_open=True), dict(onroad=None), dict(onroad=False)])
def test_park_doors_and_unknown_road_release_it(change):
  toggle = switched_off()
  assert toggle.update(**quiet())['id'].startswith('carrot-quiet-')
  assert toggle.update(**quiet(now=101.0, **change)) == {'mode': 'auto'}
  assert not toggle.active
  if change.get('onroad') is not False:
    # Still off for this drive: back to D with the doors closed switches the light off again.
    assert toggle.update(**quiet(now=102.0))['id'].startswith('carrot-quiet-')


def test_ignition_off_starts_the_next_drive_on():
  toggle = switched_off()
  toggle.observe(onroad=None)
  assert toggle.off
  toggle.observe(onroad=False)
  assert not toggle.off and toggle.state()['sameDrive'] is False
  assert toggle.update(**quiet()) == {'mode': 'auto'}


def test_clicks_while_the_road_is_unknown_or_offroad_do_nothing():
  toggle = AmbientToggle()
  toggle.observe(onroad=None, clicks=1, drive=DRIVE)
  assert not toggle.off and toggle.switches == 0
  toggle.observe(onroad=False, clicks=1, drive=DRIVE)
  assert not toggle.off and toggle.switches == 0
  toggle.observe(onroad=True, drive=DRIVE)
  assert not toggle.off and toggle.switches == 0


def test_a_changed_wayon_profile_waits_for_the_release():
  # Off means off: a profile would clear the HUD's manual override (Codex review C5). It goes out at the release.
  profile = {'mode': 'profile', 'profile': {'zone1': {'rgb': [1, 2, 3]}}}
  toggle = AmbientToggle()
  toggle.update(**quiet(user_override=profile))
  toggle.observe(onroad=True, clicks=1, drive=DRIVE)
  changed = {'mode': 'profile', 'profile': {'zone1': {'rgb': [4, 5, 6]}}}
  for now in (100.0, 101.0, 101.2):
    assert toggle.update(**quiet(now=now, user_override=changed))['id'].startswith('carrot-quiet-')
  assert toggle.update(**quiet(now=102.0, gear='park', user_override=changed)) is None  # the payload keeps the profile


def test_an_unknown_gear_releases_only_after_a_hold():
  toggle = switched_off()
  assert toggle.update(**quiet())['id'].startswith('carrot-quiet-')
  # A short dropout (stale or invalid carState) keeps it off...
  assert toggle.update(**quiet(now=100.2, gear='unknown'))['id'].startswith('carrot-quiet-')
  assert toggle.update(**quiet(now=101.1, gear='unknown'))['id'].startswith('carrot-quiet-')
  # ...a longer one may hide Park: release.
  assert toggle.update(**quiet(now=101.2, gear='unknown')) == {'mode': 'auto'}
  assert toggle.update(**quiet(now=101.4, gear='drive'))['id'].startswith('carrot-quiet-')
  # Known Park then unknown stays released.
  toggle.update(**quiet(now=102.0, gear='park'))
  assert toggle.update(**quiet(now=102.1, gear='unknown')) == {'mode': 'auto'}


def test_a_bridge_starting_with_the_gear_unknown_waits_for_a_known_gear():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE)
  assert toggle.update(**quiet(gear='unknown')) == {'mode': 'auto'}
  assert toggle.update(**quiet(now=100.1))['id'].startswith('carrot-quiet-')


def test_a_restarted_bridge_keeps_the_drives_choice(tmp_path):
  store = str(tmp_path / 'toggle.json')
  first = AmbientToggle(store=store)
  first.observe(onroad=True, drive=5_000)
  first.observe(onroad=True, clicks=1, drive=5_000)
  again = AmbientToggle(store=store)
  again.observe(onroad=True, drive=5_000)
  assert again.off and again.update(**quiet())['id'].startswith('carrot-quiet-')
  # Switched back on, a restart stays on.
  again.observe(onroad=True, clicks=1, drive=5_000)
  third = AmbientToggle(store=store)
  third.observe(onroad=True, drive=5_000)
  assert not third.off


def test_the_stored_choice_never_crosses_drives(tmp_path):
  store = str(tmp_path / 'toggle.json')
  first = AmbientToggle(store=store)
  first.observe(onroad=True, clicks=1, drive=5_000)
  later = AmbientToggle(store=store)  # restarted after its ignition-off was missed
  later.observe(onroad=True, drive=9_000)
  assert not later.off
  first.observe(onroad=True, drive=9_000)  # a new drive id without a seen ignition-off
  assert not first.off
  first.observe(onroad=True, clicks=1, drive=9_000)
  first.observe(onroad=False)
  assert not (tmp_path / 'toggle.json').exists()
  fresh = AmbientToggle(store=store)
  fresh.observe(onroad=True, drive=9_000)
  assert not fresh.off


def test_a_switch_before_the_drive_id_is_known_is_kept(tmp_path):
  store = str(tmp_path / 'toggle.json')
  toggle = AmbientToggle(store=store)
  toggle.observe(onroad=True, clicks=1)  # ignition seen by the panda, deviceState not started yet
  toggle.observe(onroad=True, drive=7_000)
  assert toggle.off
  again = AmbientToggle(store=store)
  again.observe(onroad=True, drive=7_000)
  assert again.off


def test_a_late_click_of_the_last_drive_waits_for_the_new_id_and_is_dropped(tmp_path):
  # Codex re-review 3, C6: the ignition-off was seen, then the panda says onroad before deviceState has the new id,
  # and the listener hands over the last drive's double click (found at 11 s; the new drive starts at 12 s).
  store = tmp_path / 'toggle.json'
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=True, drive=5_000_000_000)
  toggle.observe(onroad=False)
  toggle.observe(onroad=True, clicks=[11.0])
  assert not toggle.off and toggle.switches == 0
  toggle.observe(onroad=True, drive=12_000_000_000)
  assert not toggle.off and toggle.switches == 0
  assert json.loads(store.read_text()) == {'drive': 12_000_000_000, 'off': False}
  assert toggle.update(**quiet()) == {'mode': 'auto'}  # the starting release, never the quiet command


@pytest.mark.parametrize('missed', ['unknown_road', 'blocked_loop'])
def test_the_last_drives_off_never_goes_out_before_the_new_id(missed):
  # Codex re-review 4: the bridge may have missed the ignition-off (an unknown road state, or a loop that did not run
  # for a while), and the panda says onroad before deviceState has the new id.
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE, now=10.0)
  assert toggle.update(**quiet())['id'].startswith('carrot-quiet-')
  if missed == 'unknown_road':
    toggle.observe(onroad=None, now=10.2)
    toggle.observe(onroad=True, now=10.4)  # no id yet
  else:
    toggle.observe(onroad=True, now=10.0 + ambient_toggle.ONROAD_GAP_S + 0.01)  # no id yet
  assert toggle.off and toggle.update(**quiet(now=101.0)) == {'mode': 'auto'} and not toggle.active
  assert toggle.state()['sameDrive'] is False
  toggle.observe(onroad=True, drive=DRIVE + 1, now=12.0)  # the new drive starts on
  assert not toggle.off and toggle.update(**quiet(now=102.0)) == {'mode': 'auto'} and not toggle.active


def test_a_stale_device_state_in_the_middle_of_the_drive_keeps_it_off():
  # Codex re-review 5: only deviceState stops (the panda still says onroad, the bridge keeps looking every 0.2 s).
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE, now=10.0)
  for i in range(1, 30):
    toggle.observe(onroad=True, now=10.0 + 0.2 * i)  # 6 s without an id
    assert toggle.update(**quiet(now=100.0 + 0.2 * i))['blockOverspeed'] is True
  assert toggle.state()['sameDrive'] is True
  toggle.observe(onroad=True, clicks=1, now=16.0)  # a double click meanwhile waits for the id
  assert toggle.off
  toggle.observe(onroad=True, drive=DRIVE, now=16.2)
  assert not toggle.off and toggle.update(**quiet(now=107.0)) == {'mode': 'auto'}


def test_a_gap_up_to_the_limit_is_still_the_same_drive():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE, now=10.0)
  toggle.observe(onroad=True, now=10.0 + ambient_toggle.ONROAD_GAP_S)
  assert toggle.update(**quiet())['blockOverspeed'] is True


def test_a_clock_going_backwards_is_a_break_too():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=DRIVE, now=10.0)
  toggle.observe(onroad=True, now=9.0)
  assert toggle.state()['sameDrive'] is False and toggle.update(**quiet()) == {'mode': 'auto'}


def test_an_ignition_off_ends_the_drive_being_watched():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, drive=DRIVE, now=10.0)
  assert toggle.state()['sameDrive'] is True
  toggle.observe(onroad=False, now=10.2)
  assert toggle.state()['sameDrive'] is False


def test_the_same_drives_id_coming_back_sends_the_off_again():
  # After a break (an unknown road state): on (the default) meanwhile, off again once the same id is back.
  toggle = switched_off()
  toggle.observe(onroad=None)
  toggle.observe(onroad=True)
  assert toggle.update(**quiet()) == {'mode': 'auto'}
  toggle.observe(onroad=True, drive=DRIVE)
  assert toggle.off and toggle.update(**quiet(now=101.0))['id'].startswith('carrot-quiet-')


def test_a_click_of_this_drive_before_its_id_is_known_switches_once_the_id_arrives(tmp_path):
  toggle = AmbientToggle(store=str(tmp_path / 'toggle.json'))
  toggle.observe(onroad=True, clicks=[12.5])
  toggle.observe(onroad=None)  # an unknown road state in between keeps it waiting
  assert not toggle.off
  toggle.observe(onroad=True, clicks=[13.5], drive=12_000_000_000)
  assert not toggle.off and toggle.switches == 2  # off at 12.5 s, back on at 13.5 s


def test_clicks_waiting_for_the_id_are_dropped_at_an_ignition_off():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1)
  toggle.observe(onroad=False)
  toggle.observe(onroad=True, drive=DRIVE)
  assert not toggle.off and toggle.switches == 0


def test_only_the_last_few_waiting_clicks_are_kept():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=ambient_toggle.HELD_MAX + 1)
  toggle.observe(onroad=True, drive=DRIVE)
  assert toggle.switches == ambient_toggle.HELD_MAX


def test_a_click_found_before_this_drive_never_switches_it(tmp_path):
  toggle = AmbientToggle(store=str(tmp_path / 'toggle.json'))
  toggle.observe(onroad=True, drive=5_000_000_000)
  # The bridge missed the ignition-off: the last drive's click (found at 4.0 s) is taken with the next drive's id.
  toggle.observe(onroad=True, clicks=[4.0], drive=9_000_000_000)
  assert not toggle.off and toggle.switches == 0
  toggle.observe(onroad=True, clicks=[9.5], drive=9_000_000_000)
  assert toggle.off and toggle.switches == 1
  assert json.loads((tmp_path / 'toggle.json').read_text()) == {'drive': 9_000_000_000, 'off': True}


def test_a_failed_write_is_tried_again(tmp_path, monkeypatch):
  store = tmp_path / 'toggle.json'
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=True, clicks=1, drive=5_000)
  replace = ambient_toggle.os.replace

  def busy(src, dst):
    raise OSError('busy')

  monkeypatch.setattr(ambient_toggle.os, 'replace', busy)
  toggle.observe(onroad=True, clicks=1, drive=5_000)  # back on, but the write fails
  assert toggle.state()['storeError'] and json.loads(store.read_text())['off'] is True
  monkeypatch.setattr(ambient_toggle.os, 'replace', replace)
  toggle.observe(onroad=True, drive=5_000)  # the next loop writes it
  assert json.loads(store.read_text()) == {'drive': 5_000, 'off': False} and not toggle.state()['storeError']
  restarted = AmbientToggle(store=str(store))
  restarted.observe(onroad=True, drive=5_000)
  assert not restarted.off


def test_a_failed_forget_never_brings_the_last_drives_choice_back(tmp_path, monkeypatch):
  store = tmp_path / 'toggle.json'
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=True, clicks=1, drive=5_000)

  def busy(path):
    raise PermissionError('busy')

  monkeypatch.setattr(ambient_toggle.os, 'unlink', busy)
  toggle.observe(onroad=False)
  assert store.exists() and toggle.state()['storeError']
  toggle.observe(onroad=True, drive=5_000)  # the same id again (a road-state glitch): still a new start, on
  assert not toggle.off


@pytest.mark.parametrize('id_at_off', [5_000, None])
def test_a_restarted_bridge_whose_first_look_is_an_ignition_off_clears_the_stored_off(tmp_path, id_at_off):
  # Codex re-review 7: the last drive's off is stored and navdy_bridge restarts; its first look is the ignition-off
  # (with the last drive's id still in deviceState, or none), then the panda is back on before the new id.
  store = tmp_path / 'toggle.json'
  AmbientToggle(store=str(store)).observe(onroad=True, clicks=1, drive=5_000, now=99.0)
  assert json.loads(store.read_text()) == {'drive': 5_000, 'off': True}
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=False, drive=id_at_off, now=100.2)
  assert not store.exists()
  toggle.observe(onroad=True, drive=5_000, now=101.4)  # a deviceState from before the ignition-off
  toggle.observe(onroad=True, now=101.8)
  assert not toggle.off and toggle.update(**quiet()) == {'mode': 'auto'} and not toggle.active
  toggle.observe(onroad=True, drive=9_000, now=102.4)
  assert not toggle.off and toggle.update(**quiet(now=101.0)) == {'mode': 'auto'} and not toggle.active


@pytest.mark.parametrize('restarted', [False, True])
def test_a_new_drives_double_click_seen_with_the_ended_id_waits_for_the_new_id(restarted):
  # Codex re-review 7: after the ignition-off the panda is back on while deviceState still has the last drive's id, a
  # double click of the new drive completes, and the new id (its drive started at 100.4 s) arrives late. Restarted:
  # the bridge's first look is the ignition-off.
  toggle = AmbientToggle()
  if not restarted:
    toggle.observe(onroad=True, drive=50_000_000_000, now=100.0)
  toggle.observe(onroad=False, drive=50_000_000_000, now=100.2)
  toggle.observe(onroad=True, drive=50_000_000_000, now=100.4)
  toggle.observe(onroad=True, clicks=[101.26], drive=50_000_000_000, now=101.4)
  assert not toggle.off and toggle.switches == 0 and toggle.drive is None
  toggle.observe(onroad=True, drive=100_400_000_000, now=101.8)
  assert toggle.off and toggle.switches == 1 and toggle.update(**quiet())['blockOverspeed'] is True


def test_the_ended_id_is_left_alone_only_for_the_hold():
  hold = ambient_toggle.ENDED_ID_HOLD_S
  toggle = AmbientToggle()
  toggle.observe(onroad=True, drive=5_000_000_000, now=10.0)
  toggle.observe(onroad=False, now=10.2)  # deviceState no longer fresh: the id being watched is the one that ended
  toggle.observe(onroad=True, clicks=[10.3], drive=5_000_000_000, now=10.2 + hold - 0.01)
  assert toggle.drive is None and toggle.switches == 0
  # Still reported after the hold: hardwared kept the drive (only the bridge saw an ignition-off). It is taken again,
  # on as at any start, and the waiting double click switches it.
  toggle.observe(onroad=True, drive=5_000_000_000, now=10.2 + hold)
  assert toggle.drive == 5_000_000_000 and toggle.off and toggle.switches == 1
  assert toggle.state()['sameDrive'] is True


def test_a_clock_going_backwards_takes_the_ended_id_again():
  toggle = AmbientToggle()
  toggle.observe(onroad=False, drive=5_000_000_000, now=10.0)
  toggle.observe(onroad=True, drive=5_000_000_000, now=9.0)
  assert toggle.drive == 5_000_000_000 and not toggle.off


def test_an_ended_id_taken_again_never_brings_a_stored_off_back(tmp_path, monkeypatch):
  # Even when the store could not be cleared, nothing stored before an ignition-off this bridge saw is restored.
  store = tmp_path / 'toggle.json'
  AmbientToggle(store=str(store)).observe(onroad=True, clicks=1, drive=5_000, now=9.0)
  monkeypatch.setattr(ambient_toggle.os, 'unlink', lambda path: (_ for _ in ()).throw(PermissionError('busy')))
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=False, drive=5_000, now=10.0)
  assert store.exists() and toggle.state()['storeError']
  toggle.observe(onroad=True, drive=5_000, now=10.0 + ambient_toggle.ENDED_ID_HOLD_S + 1.0)
  assert toggle.drive == 5_000 and not toggle.off


def test_a_failed_forget_is_tried_again_while_offroad(tmp_path, monkeypatch):
  store = tmp_path / 'toggle.json'
  toggle = AmbientToggle(store=str(store))
  toggle.observe(onroad=True, clicks=1, drive=5_000, now=10.0)
  unlink = ambient_toggle.os.unlink
  monkeypatch.setattr(ambient_toggle.os, 'unlink', lambda path: (_ for _ in ()).throw(PermissionError('busy')))
  toggle.observe(onroad=False, now=10.2)
  assert store.exists()
  monkeypatch.setattr(ambient_toggle.os, 'unlink', unlink)
  toggle.observe(onroad=False, now=10.4)
  assert not store.exists()


def test_every_ignition_off_clears_the_store_but_offroad_looks_do_not_keep_unlinking(tmp_path, monkeypatch):
  store = tmp_path / 'toggle.json'
  unlinked = []
  unlink = ambient_toggle.os.unlink
  monkeypatch.setattr(ambient_toggle.os, 'unlink', lambda path: (unlinked.append(path), unlink(path)))
  toggle = AmbientToggle(store=str(store))
  for i in range(5):
    toggle.observe(onroad=False, now=5.0 + 0.2 * i)  # nothing stored yet: one look is enough
  assert len(unlinked) == 1
  for drive, start in ((5_000, 10.0), (9_000, 20.0)):
    toggle.observe(onroad=True, clicks=1, drive=drive, now=start)
    assert json.loads(store.read_text()) == {'drive': drive, 'off': True}
    for i in range(5):
      toggle.observe(onroad=False, now=start + 1.0 + 0.2 * i)
    assert not store.exists()
  assert len(unlinked) == 3


def test_a_broken_store_only_reports(tmp_path):
  toggle = AmbientToggle(store=str(tmp_path / 'missing' / 'toggle.json'))
  toggle.observe(onroad=True, clicks=1, drive=5_000)
  assert toggle.off and toggle.state()['storeError']
  (tmp_path / 'bad.json').write_text('{')
  broken = AmbientToggle(store=str(tmp_path / 'bad.json'))
  broken.observe(onroad=True, drive=5_000)
  assert not broken.off  # unreadable: start on, and the file is written afresh
  assert json.loads((tmp_path / 'bad.json').read_text()) == {'drive': 5_000, 'off': False}


@pytest.mark.parametrize('user', [{'mode': 'manual', 'id': 'phone'}, {'mode': 'auto'}, {'mode': 'profile'}])
def test_release_leaves_the_users_own_command_alone(user):
  toggle = switched_off()
  toggle.update(**quiet(user_override=user))
  toggle.observe(onroad=True, clicks=1, drive=DRIVE)
  assert toggle.update(**quiet(now=101.0, user_override=user)) is None


def test_module_constants_keep_a_double_click_apart_from_a_long_cancel():
  # The long cancel (CancelButtonMode 2 AlwaysLateral switch, lateral off in other modes) needs a hold of about 0.7 s.
  assert ambient_toggle.CLICK_HOLD_S < 0.7
  assert ambient_toggle.CLICK_GAP_S < 3.0  # inside the driver monitoring triple-press window
