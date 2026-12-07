"""Traverse: carState.lateralSensorsNotReady from the EBCM's sensor status (0x1E9 byte4 high nibble, lateral_sensors.py).
Not ready from a frame with 0xA until frames without it spanned 0.2 s with no gap over 0.1 s, and back to as before this
watch once 0x1E9 stops for 0.5 s, every frame at its own CAN time. The GM controller sends no active LKA command while it
is set."""
import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.gm.lateral_sensors import GAP_NANOS, READY_NANOS, STALE_NANOS, UNVERIFIED, LateralSensorsWatch
from opendbc.car.gm.tests.test_display_speed import (MemoryParams, build_cp, controller_state, frames,  # noqa: F401
                                                     parser_state, runtime)
from opendbc.car.gm.values import CAR, DBC

TRAVERSE_PT = DBC[CAR.CHEVROLET_TRAVERSE][Bus.pt]
EBCM_VEHICLE_DYNAMIC = 0x1E9
MS = 1_000_000
T0 = 1_000 * MS
READY_MS, STALE_MS, GAP_MS = READY_NANOS // MS, STALE_NANOS // MS, GAP_NANOS // MS


def decode(dat: bytes):
  parser = CANParser(TRAVERSE_PT, [("EBCMVehicleDynamic", float('nan'))], 0)
  parser.update([(T0, [(EBCM_VEHICLE_DYNAMIC, dat, 0)])])
  return parser.vl["EBCMVehicleDynamic"]


def test_sensor_status_is_byte4_high_nibble_and_leaves_the_yaw_rate_alone():
  # 000002bd frames: byte4 0xA0 at ignition, 0x00 after the sensors were verified; the low nibble is YawRate's top
  for byte4, byte5, status, yaw_raw in [(0xA0, 0x00, 0xA, 0), (0x00, 0x00, 0, 0), (0xA3, 0x40, 0xA, 0x340),
                                        (0x0F, 0xFF, 0, -1)]:
    vl = decode(bytes([0, 0, 0, 0, byte4, byte5, 0, 0]))
    assert vl["SensorStatus"] == status
    assert vl["YawRate"] == pytest.approx(yaw_raw * 0.625)
  dat = CANPacker(TRAVERSE_PT).make_can_msg("EBCMVehicleDynamic", 0, {"SensorStatus": UNVERIFIED})[1]
  assert dat[4] == 0xA0 and sum(dat) == 0xA0


class Feed:
  """Updates at given ms with the 0x1E9 frames (ms, status) received in them."""
  def __init__(self):
    self.watch = LateralSensorsWatch()

  def __call__(self, now_ms, frames_ms=(), newest_length=8):
    return self.watch.update([s for _, s in frames_ms], [T0 + ms * MS for ms, _ in frames_ms], T0 + now_ms * MS,
                             newest_length)


def first_ready(feed, start_ms, end_ms, status=0, every_ms=20, update_ms=10):
  """50 Hz frames of status from start_ms, one update every update_ms: ms of the first ready update."""
  for now in range(start_ms, end_ms, update_ms):
    got = [(ms, status) for ms in range(start_ms, now + 1, every_ms) if ms > now - update_ms]
    if not feed(now, got):
      return now
  return None


def test_not_ready_from_the_flag_until_clear_frames_spanned_0_2_s():
  feed = Feed()
  assert not feed(0)  # nothing received yet: as before
  assert all(feed(ms, [(ms, UNVERIFIED)] if ms % 20 == 0 else []) for ms in range(0, 6000, 10))
  assert first_ready(feed, 6000, 7000) == 6000 + READY_MS


@pytest.mark.parametrize("update_ms", [5, 10, 20, 60, 160])
def test_times_do_not_depend_on_how_frames_are_read(update_ms):
  # card behind or ahead: the same frames, one to several per update
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  ready = first_ready(feed, 20, 1000, update_ms=update_ms)
  # ready at the first update that has read the frame READY_MS after the first clear one
  assert ready == next(now for now in range(20, 1000, update_ms) if now >= 20 + READY_MS)


@pytest.mark.parametrize("update_ms", [10, 20, 40])
def test_lost_after_0_5_s_without_a_frame_whatever_the_update_rate(update_ms):
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  gone = next(now for now in range(update_ms, 2000, update_ms) if not feed(now))
  assert gone == next(now for now in range(update_ms, 2000, update_ms) if now >= STALE_MS)


def test_one_clear_frame_then_silence_waits_for_the_stale_time():
  # a lone frame without the flag is not 0.2 s of them: still not ready until 0x1E9 counts as lost
  feed = Feed()
  assert feed(0, [(0, UNVERIFIED)]) and feed(20, [(20, 0)])
  assert next(now for now in range(30, 1000, 10) if not feed(now)) == 20 + STALE_MS


@pytest.mark.parametrize("read_together", [False, True])
def test_a_gap_between_clear_frames_starts_the_count_again(read_together):
  # 40 -> 180 ms has no frame: the count starts again at 180 ms, also when 180-220 ms come in one update
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  feed(20, [(20, 0)])
  feed(40, [(40, 0)])
  later = [(ms, 0) for ms in range(180, 400, 20)]
  if read_together:
    assert feed(220, later[:3])
    rest = later[3:]
  else:
    rest = later
  ready = next(ms for ms, status in rest if not feed(ms, [(ms, status)]))
  assert ready == 180 + READY_MS
  # within GAP_MS it is one run
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  times = [20, 20 + GAP_MS, 20 + READY_MS]
  assert [feed(ms, [(ms, 0)]) for ms in times] == [True, True, False]


def test_a_cleared_flag_inside_one_update_counts_from_its_first_clear_frame():
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  assert feed(100, [(20, UNVERIFIED), (40, 0), (60, 0), (80, 0), (100, 0)])
  assert not feed(240, [(ms, 0) for ms in range(120, 260, 20)])  # 40 + 200 = 240
  # and a flag after clear frames in one update holds it again
  assert feed(300, [(260, 0), (280, UNVERIFIED), (300, 0)])


def test_short_frames():
  # the parser reads the bytes a short frame lacks as 0, which would look verified: a short newest frame without the
  # flag counts as not received
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  assert all(feed(ms, [(ms, 0)], newest_length=4) for ms in range(20, STALE_MS, 20))
  assert not feed(STALE_MS, [(STALE_MS, 0)], newest_length=4)
  # 0xA needs byte 4, so it counts whatever the length; a real 0xA before a short frame in one update holds again
  assert feed(600, [(580, UNVERIFIED), (600, 0)], newest_length=4)
  assert feed(620, [(620, UNVERIFIED)], newest_length=5)


def test_more_frames_than_kept_times_uses_the_newest():
  # the parser keeps 500 frame times; 501 frames in one update (card 10 s behind) must not raise
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  values = [UNVERIFIED] + [0] * 500
  times = [T0 + (20 + 20 * i) * MS for i in range(500)]
  assert not feed.watch.update(values, times, times[-1])
  assert feed.watch.update([0, UNVERIFIED], times[-1:], times[-1] + 20 * MS)


def test_ready_at_once_when_already_verified_at_start():
  # openpilot restarted mid-drive: the sensors were verified long ago
  feed = Feed()
  assert not any(feed(ms, [(ms, 0)] if ms % 20 == 0 else []) for ms in range(0, 1000, 10))


@pytest.mark.parametrize("value", [0x1, 0x5, 0x8, 0xF])
def test_other_values_hold_nothing_back(value):
  # only 0x0 and 0xA were ever seen; nothing shows another value makes the EPS refuse
  feed = Feed()
  assert not any(feed(ms, [(ms, value)] if ms % 20 == 0 else []) for ms in range(0, 1000, 10))


def test_a_lost_message_holds_nothing_back_and_a_new_flag_counts_again():
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  assert feed(STALE_MS - 10) and not feed(STALE_MS)
  assert feed(700, [(700, UNVERIFIED)])
  # back after a gap already clear: ready without waiting again, like a restart
  feed = Feed()
  feed(0, [(0, UNVERIFIED)])
  assert not feed(STALE_MS)
  assert not feed(600, [(600, 0)])


def ebcm(packer, status):
  return packer.make_can_msg("EBCMVehicleDynamic", 0, {"SensorStatus": status})


def test_traverse_car_state_from_real_can(runtime):  # noqa: F811
  ci, packer = parser_state(runtime)
  pt = ci.can_parsers[Bus.pt]
  assert pt.message_states[EBCM_VEHICLE_DYNAMIC].ignore_alive  # never part of canValid
  t = T0
  out = []
  for i in range(200):
    t += 10 * MS
    status = UNVERIFIED if i < 100 else 0
    out.append(ci.update([(t, frames(packer) + ([ebcm(packer, status)] if i % 2 == 0 else []))]).lateralSensorsNotReady)
  assert all(out[:100 + READY_MS // 10]) and not any(out[100 + READY_MS // 10:])
  # several CAN messages read together (card behind): frames keep their own times
  ci, packer = parser_state(runtime)
  t = T0
  ci.update([(t, frames(packer) + [ebcm(packer, UNVERIFIED)])])
  batch = [(t + ms * MS, frames(packer) + [ebcm(packer, 0)]) for ms in range(20, 240, 20)]
  assert ci.update(batch[:6]).lateralSensorsNotReady            # 20-120 ms
  assert not ci.update(batch[6:]).lateralSensorsNotReady        # 140-220 ms: 20 + 200
  # flag again, then 0x1E9 gone with the rest of the bus still coming: as before, after 0.5 s
  t += 300 * MS
  for i in range(80):
    t += 10 * MS
    ret = ci.update([(t, frames(packer) + ([ebcm(packer, UNVERIFIED)] if i == 0 else []))])
    assert ret.lateralSensorsNotReady == (i < STALE_MS // 10)


def test_short_real_frames_keep_it_not_ready(runtime):  # noqa: F811
  ci, packer = parser_state(runtime)
  t = T0
  ci.update([(t, frames(packer) + [ebcm(packer, UNVERIFIED)])])
  short = (EBCM_VEHICLE_DYNAMIC, bytes(4), 0)
  for i in range(1, STALE_MS // 10):
    t += 10 * MS
    assert ci.update([(t, frames(packer) + ([short] if i % 2 == 0 else []))]).lateralSensorsNotReady


@pytest.mark.parametrize("candidate", [CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_MALIBU_ASCM])
def test_other_gm_cars_never_set_it(runtime, candidate):  # noqa: F811
  ci, packer = parser_state(runtime, candidate)
  t = T0
  for _ in range(100):
    t += 10 * MS
    assert not ci.update([(t, frames(packer) + [ebcm(packer, UNVERIFIED)])]).lateralSensorsNotReady
  assert EBCM_VEHICLE_DYNAMIC not in ci.can_parsers[Bus.pt].message_states


def lka_commands(runtime, monkeypatch, not_ready, frames_n=100):
  monkeypatch.setattr(runtime.controller, "Params", MemoryParams)
  controller = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAVERSE], build_cp(runtime))
  parser = CANParser(TRAVERSE_PT, [("ASCMLKASteeringCmd", float('nan'))], 0)
  cc = structs.CarControl(enabled=True, latActive=True)  # e.g. made from the carState before the flag, or joystick
  cc.actuators.torque = 0.5
  state = controller_state()
  state.out.lateralSensorsNotReady = not_ready
  sent = []
  for tick in range(frames_n):
    now = T0 + tick * 10 * MS
    output, can_sends = controller.update(cc.as_reader(), state, now)
    lka = [(addr, dat, bus) for addr, dat, bus in can_sends if addr == 0x180]
    if lka:
      parser.update([(now, lka)])
      sent.append((parser.vl["ASCMLKASteeringCmd"]["LKASteeringCmdActive"], parser.vl["ASCMLKASteeringCmd"]["LKASteeringCmd"],
                   output.torqueOutputCan))
  return sent


def test_controller_sends_no_active_lka_command_while_not_ready(runtime, monkeypatch):  # noqa: F811
  held = lka_commands(runtime, monkeypatch, True)
  assert held and all(active == 0 and torque == 0 and out == 0 for active, torque, out in held)
  steering = lka_commands(runtime, monkeypatch, False)
  assert any(active == 1 for active, _, _ in steering) and max(abs(out) for _, _, out in steering) > 0
