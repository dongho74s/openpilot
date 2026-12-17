"""A Traverse radar that starts after the CAN fingerprint is waited for, not dropped for the whole drive (00000316)."""
from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.values import CAR, CanBus
from opendbc.car.gm.tests import test_display_speed

runtime = test_display_speed.runtime  # the Params-free GM fixture

RADAR = set(range(0x460, 0x460 + 21))  # header + 20 slots, what the interface reads


def traverse_fingerprint(vision=True, radar=RADAR):
  fp = gen_empty_fingerprint()
  fp[0].update({0x1e9: 8, 0x184: 8})
  if vision:
    # As on the car (00000316): the camera's object header is 6 bytes, its tracks 8.
    fp[CanBus.OBSTACLE].update({0x420: 6, **{addr: 8 for addr in range(0x421, 0x42d)}})
  fp[CanBus.OBSTACLE].update({addr: 8 for addr in radar})
  return fp


def cp(runtime, fp, candidate=CAR.CHEVROLET_TRAVERSE):
  return runtime.interface.CarInterface.get_params(candidate, fp, [], True, True, False)


def late(runtime, fp, candidate=CAR.CHEVROLET_TRAVERSE):
  return runtime.interface.CarInterface.late_fingerprint_messages(candidate, fp)


def test_object_bus_without_radar_asks_for_the_whole_radar_stream(runtime):
  assert late(runtime, traverse_fingerprint(radar=())) == {CanBus.OBSTACLE: RADAR}
  assert cp(runtime, traverse_fingerprint(radar=())).radarUnavailable


def test_partial_radar_asks_for_the_whole_stream_again(runtime):
  # Pieces from the fingerprint must not count toward a radar that later sends only the rest.
  fp = traverse_fingerprint(radar=range(0x460, 0x474))
  assert late(runtime, fp) == {CanBus.OBSTACLE: RADAR}
  assert cp(runtime, fp).radarUnavailable


def test_wrong_length_radar_message_counts_as_missing(runtime):
  fp = traverse_fingerprint()
  fp[CanBus.OBSTACLE][0x465] = 4
  assert late(runtime, fp) == {CanBus.OBSTACLE: RADAR}
  assert cp(runtime, fp).radarUnavailable


def test_any_camera_object_message_shows_the_object_bus(runtime):
  fp = traverse_fingerprint(vision=False, radar=())
  fp[CanBus.OBSTACLE][0x440] = 8  # header still late, a track already there
  assert late(runtime, fp) == {CanBus.OBSTACLE: RADAR}


def test_full_radar_decides_at_once_and_uses_the_radar(runtime):
  fp = traverse_fingerprint()
  assert late(runtime, fp) == {}
  assert not cp(runtime, fp).radarUnavailable


def test_harness_without_object_bus_does_not_wait(runtime):
  fp = traverse_fingerprint(vision=False, radar=())
  assert late(runtime, fp) == {}
  assert cp(runtime, fp).radarUnavailable


def test_other_gm_cars_do_not_wait(runtime):
  for candidate in (CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_MALIBU):
    assert late(runtime, traverse_fingerprint(radar=()), candidate) == {}


def test_late_radar_completed_by_get_car_is_used(runtime):
  # What get_car hands over once a whole radar cycle came after the fingerprint (00000316: at 1.29 s).
  fp = traverse_fingerprint(radar=())
  for addr in late(runtime, fp)[CanBus.OBSTACLE]:
    fp[CanBus.OBSTACLE][addr] = 8
  assert late(runtime, fp) == {}
  assert not cp(runtime, fp).radarUnavailable
