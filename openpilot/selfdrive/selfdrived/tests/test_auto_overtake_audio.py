"""Automatic lane-change voice announcement.

SelfdriveD.update_auto_overtake_events watches modelV2.meta.desire (the
DesireHelper's desire, published by modeld). When it flips to
laneChangeLeft/Right a lane change has started; the event rings the
"차선변경 합니다" voice (EventName.audioLaneChange -> AudibleAlert.laneChange
-> audio_lane_change.wav) exactly once per change.

Every automatic change rings, whether it comes from auto-overtake or from
an ATC navigation maneuver (turn, fork, or a lane disappearing): the
navigation only decides that a change is needed, the desire flip is the
change actually starting. The old fork-transition announcement in
update_events was removed because this covers ATC changes too — keeping
both would double-announce one lane change.

The method is exercised by AST-extracting it from selfdrived.py, the same
way test_model_startup_events.py tests update_events without device
drivers. The ATC type-change block of update_events is extracted the same
way to verify the fork transition no longer announces on its own.
"""
import ast
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import log

ROOT = Path(__file__).resolve().parents[1]
EventName = log.OnroadEvent.EventName


def load_method():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_auto_overtake_events')
  wrapper = ast.parse('def check(self, CS): pass')
  wrapper.body[0].body = method.body
  ns = {'log': log, 'EventName': EventName, 'LaneChangeState': log.LaneChangeState,
        'ATC_FORK_VOICE_DIST_M': 350}
  exec(compile(ast.fix_missing_locations(wrapper), '<auto overtake audio>', 'exec'), ns)
  return ns['check']


def load_atc_block():
  """Extract the carrotMan atcType-change block from update_events."""
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_events')
  stmt = next(n for n in method.body if isinstance(n, ast.If) and
              ast.unparse(n.test) == "self.sm.alive['carrotMan']")
  wrapper = ast.parse('def check_atc(self): pass')
  wrapper.body[0].body = [stmt]
  ns = {'EventName': EventName}
  exec(compile(ast.fix_missing_locations(wrapper), '<atc audio>', 'exec'), ns)
  return ns['check_atc']


class FakeSM(dict):
  def __init__(self):
    super().__init__(
      modelV2=SimpleNamespace(meta=SimpleNamespace(desire=log.Desire.none, laneChangeState=log.LaneChangeState.off,
                                                   laneChangeAutoRequest=False)),
      carrotMan=SimpleNamespace(atcType='none', xDistToTurn=1000),
    )
    self.alive = {'modelV2': True, 'carrotMan': True}


def drive():
  return SimpleNamespace(sm=FakeSM(), events=set(), _desire_prev=log.Desire.none,
                         _lc_state_prev=log.LaneChangeState.off, _lc_announced=False,
                         _atc_voice_announced=False, _atc_voice_pending=False,
                         _atc_voice_side='', _atc_voice_dist_prev=None)


def step(state, desire, *, left_blinker=False, right_blinker=False, atc_type='none', model_alive=True,
         lc_state=log.LaneChangeState.off, auto_request=False, atc_dist=1000):
  """Feed one frame; returns True if the voice event rang."""
  state.sm['modelV2'].meta.desire = desire
  state.sm['modelV2'].meta.laneChangeState = lc_state
  state.sm['carrotMan'].atcType = atc_type
  state.sm['carrotMan'].xDistToTurn = atc_dist
  state.sm['modelV2'].meta.laneChangeAutoRequest = auto_request
  state.sm.alive['modelV2'] = model_alive
  cs = SimpleNamespace(leftBlinker=left_blinker, rightBlinker=right_blinker)
  state.events.clear()
  _METHOD(state, cs)
  return bool(state.events & {EventName.audioLaneChange, EventName.audioLaneChangeRoute})


def atc_step(state, atc_type):
  """Feed one atcType change through update_events' ATC block.

  Returns the set of events the block added (audioTurn or nothing)."""
  state.sm['carrotMan'].atcType = atc_type
  state.events.clear()
  _ATC(state)
  return set(state.events)


_METHOD = load_method()
_ATC = load_atc_block()


def test_auto_overtake_left_rings_once():
  state = drive()
  # No change yet: silence.
  assert not step(state, log.Desire.none)
  # Auto-overtake left starts: rings.
  assert step(state, log.Desire.laneChangeLeft)
  # Desire held through starting/finishing: no repeat.
  assert not step(state, log.Desire.laneChangeLeft)
  assert not step(state, log.Desire.laneChangeLeft)
  # Change finished: silence.
  assert not step(state, log.Desire.none)
  # A new left change rings again.
  assert step(state, log.Desire.laneChangeLeft)


def test_auto_overtake_return_right_rings():
  state = drive()
  # Return to the original (right) lane: also an automatic change, rings.
  assert step(state, log.Desire.laneChangeRight)
  assert not step(state, log.Desire.laneChangeRight)
  assert not step(state, log.Desire.none)


def test_lever_lane_change_silent():
  state = drive()
  # Driver's own lever change: physical stalk blinker on, no voice.
  assert not step(state, log.Desire.laneChangeLeft, left_blinker=True)
  assert not step(state, log.Desire.laneChangeRight, right_blinker=True)
  # A lever change must not consume the announcement: the next automatic
  # change still rings.
  assert step(state, log.Desire.laneChangeLeft)


def test_atc_lane_change_rings():
  state = drive()
  # An ATC navigation change is an automatic lane change too: the desire
  # flip rings the voice even while nav guidance is active. This is what
  # the driver actually hears on the road — nav on, lane disappearing
  # or a turn coming up — and it must not be suppressed.
  for atc_type in ('fork left', 'fork right', 'fork left prepare',
                   'turn left', 'turn right', 'atc left', 'atc right'):
    assert step(state, log.Desire.laneChangeLeft, atc_type=atc_type), atc_type
    assert not step(state, log.Desire.laneChangeLeft, atc_type=atc_type), atc_type
    assert not step(state, log.Desire.none, atc_type=atc_type), atc_type


def test_modelv2_not_alive_skips_and_recovers():
  state = drive()
  # modelV2 down: no ring, and the previous desire is not consumed.
  assert not step(state, log.Desire.laneChangeLeft, model_alive=False)
  assert state._desire_prev == log.Desire.none
  # modelV2 back: the change in progress still rings (caught late, once).
  assert step(state, log.Desire.laneChangeLeft, model_alive=True)
  assert not step(state, log.Desire.laneChangeLeft, model_alive=True)


def test_fork_transition_does_not_announce():
  state = SimpleNamespace(sm=FakeSM(), events=set(), atc_type_last='')
  # prepare -> fork, with no desire flip: the lane-change voice must not
  # ring here. The desire flip in update_auto_overtake_events is the only
  # announcement; ringing here too would double-announce one lane change.
  assert atc_step(state, 'fork left prepare') == set()
  assert atc_step(state, 'fork left') == set()
  assert state.atc_type_last == 'fork left'


def test_fork_to_turn_still_rings_turn():
  state = SimpleNamespace(sm=FakeSM(), events=set(), atc_type_last='')
  # The turn chime is untouched: fork -> turn still rings audioTurn.
  assert atc_step(state, 'fork left') == set()
  assert atc_step(state, 'turn left') == {EventName.audioTurn}
  assert state.atc_type_last == 'turn left'
  # And a prepare -> turn switch stays silent for the turn chime, as before.
  assert atc_step(state, 'turn right prepare') == set()
  assert atc_step(state, 'turn right') == set()
  assert EventName.audioLaneChange not in state.events


def test_prepare_stage_rings_early_once():
  state = drive()
  # Prepare entry (blinker phase): rings before the car moves.
  assert step(state, log.Desire.none, lc_state=log.LaneChangeState.preLaneChange)
  # Still preparing: no repeat.
  assert not step(state, log.Desire.none, lc_state=log.LaneChangeState.preLaneChange)
  # Change starts: already announced, no second ring.
  assert not step(state, log.Desire.laneChangeLeft, lc_state=log.LaneChangeState.laneChangeStarting)
  assert not step(state, log.Desire.laneChangeLeft, lc_state=log.LaneChangeState.laneChangeFinishing)
  # Finished: latch clears, next prepare rings again.
  assert not step(state, log.Desire.none, lc_state=log.LaneChangeState.off)
  assert step(state, log.Desire.none, lc_state=log.LaneChangeState.preLaneChange)


def test_prepare_cancelled_still_rang_and_rearms():
  state = drive()
  assert step(state, log.Desire.none, lc_state=log.LaneChangeState.preLaneChange)
  # Cancelled back to off without starting: latch clears for the next one.
  assert not step(state, log.Desire.none, lc_state=log.LaneChangeState.off)
  assert step(state, log.Desire.none, lc_state=log.LaneChangeState.preLaneChange)


def test_lever_prepare_silent():
  state = drive()
  assert not step(state, log.Desire.none, left_blinker=True,
                  lc_state=log.LaneChangeState.preLaneChange)
  assert not step(state, log.Desire.laneChangeLeft, left_blinker=True,
                  lc_state=log.LaneChangeState.laneChangeStarting)


def test_auto_request_rings_even_with_blinker_lit():
  state = drive()
  # Automatic change (ATC/auto-overtake) with the stalk blinker already
  # on: the voice rings at prepare entry (2026-12-16 route 1ad: two
  # automatic changes were silenced by the blinker alone).
  assert step(state, log.Desire.none, left_blinker=True, auto_request=True,
              lc_state=log.LaneChangeState.preLaneChange)
  assert not step(state, log.Desire.laneChangeLeft, left_blinker=True, auto_request=True,
                  lc_state=log.LaneChangeState.laneChangeStarting)
  assert not step(state, log.Desire.none, lc_state=log.LaneChangeState.off)
  # Desire-flip fallback with blinker + automatic request rings too.
  assert step(state, log.Desire.laneChangeRight, right_blinker=True, auto_request=True)
  assert not step(state, log.Desire.none, lc_state=log.LaneChangeState.off)
  # Pure manual lever change (blinker, no automatic request): silent.
  assert not step(state, log.Desire.none, left_blinker=True,
                  lc_state=log.LaneChangeState.preLaneChange)
  assert not step(state, log.Desire.laneChangeLeft, left_blinker=True,
                  lc_state=log.LaneChangeState.laneChangeStarting)


def test_atc_fork_prepare_rings_early_once():
  state = drive()
  # Fork prepare far away: no ring yet ("prepare" alone is >25 s out).
  assert not step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=800)
  # Within the voice distance: rings at the prepare stage, once.
  assert step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=215)
  assert not step(state, log.Desire.none, atc_type='fork left', atc_dist=180)
  # Canceled and re-entered at the turn point: no second ring, and the
  # preLaneChange/desire announcement it covered is suppressed.
  assert not step(state, log.Desire.none, atc_type='fork left canceled', atc_dist=60)
  assert not step(state, log.Desire.none, atc_type='fork left', atc_dist=0,
                  lc_state=log.LaneChangeState.preLaneChange)
  assert not step(state, log.Desire.laneChangeLeft, atc_type='fork left', atc_dist=0,
                  lc_state=log.LaneChangeState.laneChangeStarting)
  assert not step(state, log.Desire.none, atc_type='fork left', atc_dist=0,
                  lc_state=log.LaneChangeState.off)
  # A second lane change for the same fork announces normally.
  assert step(state, log.Desire.none, atc_type='fork left', atc_dist=0,
              lc_state=log.LaneChangeState.preLaneChange)
  assert not step(state, log.Desire.none, atc_type='none', atc_dist=0,
                  lc_state=log.LaneChangeState.off)
  # Maneuver ended: the next fork prepare rings again.
  assert step(state, log.Desire.none, atc_type='fork right prepare', atc_dist=300)


def test_atc_fork_voice_rearms_on_new_guidance_and_direction_flip():
  state = drive()
  assert step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=300)
  # Distance jumps up: a new guidance, ring again when it comes in range.
  assert not step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=900)
  assert step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=320)
  # Direction flip is a different maneuver.
  assert step(state, log.Desire.none, atc_type='fork right prepare', atc_dist=300)
  # Turn/straight prepare never rings the lane-change voice.
  assert not step(state, log.Desire.none, atc_type='turn left prepare', atc_dist=200)
  assert not step(state, log.Desire.none, atc_type='straight prepare', atc_dist=200)


def test_route_change_uses_route_voice_and_overtake_uses_plain():
  # Navigation-route (ATC fork) change: route voice, not the plain one.
  state = drive()
  assert step(state, log.Desire.none, atc_type='fork right', atc_dist=515, auto_request=True,
              lc_state=log.LaneChangeState.preLaneChange)
  assert EventName.audioLaneChangeRoute in state.events
  assert EventName.audioLaneChange not in state.events
  # Auto-overtake (no navigation maneuver): plain voice.
  state = drive()
  assert step(state, log.Desire.laneChangeLeft, auto_request=True)
  assert EventName.audioLaneChange in state.events
  assert EventName.audioLaneChangeRoute not in state.events
  # Fork early ring (350 m, still prepare): route voice.
  state = drive()
  assert step(state, log.Desire.none, atc_type='fork left prepare', atc_dist=300)
  assert EventName.audioLaneChangeRoute in state.events
