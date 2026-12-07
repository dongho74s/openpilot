import unittest
import cv2
import numpy as np
from signal_tracker import SignalTracker, night_proposals, day_proposals, lamp_evidence, small_percentile


def detection(state, box=None, source='test'):
  return dict(raw=state, box=box or [100,100,140,110], quality=.8, source=source)


class TestCausalState(unittest.TestCase):
  def setUp(self):
    self.observer=SignalTracker()
    self.time=1.

  def step(self, state, box=None, source='test'):
    result=self.observer.update(self.time, [] if state is None else [detection(state,box,source)])
    self.time+=.05
    return result

  def red_then_green(self):
    for _ in range(5):self.step('red')
    for _ in range(5):result=self.step('green')
    self.assertEqual(result['state'],'green')

  def test_startup_green_is_unarmed(self):
    for _ in range(20):result=self.step('green')
    self.assertEqual(result['state'],'unknown')

  def test_confirmation_not_single_frame(self):
    for _ in range(5):self.step('red')
    self.assertEqual(self.step('green')['state'],'unknown')
    for _ in range(3):result=self.step('green')
    self.assertEqual(result['state'],'green')

  def test_contradictory_red_removes_green_immediately(self):
    self.red_then_green()
    self.assertNotEqual(self.step('red')['state'],'green')

  def test_unknown_does_not_extend_support(self):
    self.red_then_green()
    self.assertEqual(self.step('unknown')['state'],'green')
    for _ in range(4):result=self.step('unknown')
    self.assertEqual(result['state'],'unknown')

  def test_lost_track_expires(self):
    self.red_then_green()
    for _ in range(4):result=self.step(None)
    self.assertEqual(result['state'],'unknown')

  def test_input_gap_resets_arming(self):
    self.red_then_green();self.time+=.3
    for _ in range(6):result=self.step('green')
    self.assertEqual(result['state'],'unknown')

  def test_new_location_does_not_inherit_green(self):
    self.red_then_green()
    for _ in range(8):result=self.step('green',[300,100,340,110])
    self.assertEqual(result['state'],'unknown')

  def test_disagreeing_confirmed_tracks_abstain(self):
    for _ in range(5):
      self.observer.update(self.time,[detection('red'),detection('red',[300,100,340,110])]);self.time+=.05
    for _ in range(5):
      result=self.observer.update(self.time,[detection('green'),detection('red',[300,100,340,110])]);self.time+=.05
    self.assertEqual(result['state'],'unknown')

  def test_two_frame_cadence_confirms_but_long_gap_restarts(self):
    for t in [1., 1.1004, 1.2008]:
      result = self.observer.update(t, [detection('red')])
    self.assertEqual(result['state'], 'red')
    for t in [1.3009, 1.4011, 1.5012]:
      result = self.observer.update(t, [detection('green')])
    self.assertEqual(result['state'], 'green')
    result = self.observer.update(1.64, [])
    self.assertEqual(result['state'], 'unknown')
    result = self.observer.update(1.65, [detection('red')])
    self.assertEqual(result['state'], 'unknown')

  def test_recorded_internal_worker_cadence_confirms_each_color(self):
    # The 150-200 ms measured duty-limited cadence used to reset every sample.
    for t in [1., 1.2, 1.35]:
      result = self.observer.update(t, [detection('red')])
    self.assertEqual(result['state'], 'red')
    for t in [1.55, 1.75]:
      result = self.observer.update(t, [detection('green')])
      self.assertEqual(result['state'], 'unknown')
    result = self.observer.update(1.95, [detection('green')])
    self.assertEqual(result['state'], 'green')
    # Continuity tolerance does not extend output freshness.
    self.assertEqual(self.observer.update(2.09, [])['state'], 'unknown')

  def test_unknown_breaks_color_count_despite_long_track_history(self):
    for t in [1., 1.2, 1.4, 1.6]:
      self.observer.update(t, [detection('red')])
    self.observer.update(1.8, [detection('green')])
    self.observer.update(2., [detection('unknown')])
    self.observer.update(2.2, [detection('green')])
    self.assertEqual(self.observer.update(2.4, [detection('green')])['state'], 'unknown')
    self.assertEqual(self.observer.update(2.6, [detection('green')])['state'], 'green')

  def test_yellow_confirms_standalone_like_red(self):
    # Yellow is a stop signal, not a go signal: it confirms on its own.
    # Green still needs a prior red (see test_startup_green_is_unarmed).
    for _ in range(5):
      result = self.step('yellow')
    self.assertEqual(result['state'], 'yellow')

  def test_steady_yellow_pattern_after_continuous_light(self):
    for _ in range(40):  # 2 s of continuous yellow at 20 Hz
      result = self.step('yellow', source='detected')
    track = result['tracks'][0]
    self.assertEqual(track['yellow_pattern'], 'steady')
    self.assertEqual(result['state'], 'yellow')

  def test_flashing_yellow_pattern_after_two_blinks(self):
    # ~1 Hz blink: 0.5 s on, 0.5 s off, repeated. A production source is
    # needed: after a dark phase the track reacquires only a real housing.
    for _ in range(10): result = self.step('yellow', source='detected')
    for _ in range(10): result = self.step(None)
    for _ in range(10): result = self.step('yellow', source='detected')
    for _ in range(10): result = self.step(None)
    for _ in range(10): result = self.step('yellow', source='detected')
    track = result['tracks'][0]
    self.assertEqual(track['yellow_pattern'], 'flashing')
    self.assertEqual(result['state'], 'yellow')

  def test_single_dark_gap_is_not_flashing_yet(self):
    # One blink is not enough: the consumer must decel first and only skip
    # the stop once flashing is confirmed.
    for _ in range(10): result = self.step('yellow', source='detected')
    for _ in range(10): result = self.step(None)
    for _ in range(10): result = self.step('yellow', source='detected')
    self.assertEqual(result['tracks'][0]['yellow_pattern'], 'unknown')

  def test_late_result_is_invalid_without_erasing_red_identity(self):
    from openpilot.selfdrive.modeld.signal_tracking_shadow import result_fields
    for t in [1., 1.2, 1.4]:
      result = self.observer.update(t, [detection('red')])
    fields = result_fields(result, 208.)
    self.assertFalse(fields['fresh'])
    self.assertEqual(fields['prediction'], 'unknown')
    for t in [1.6, 1.8, 2.]:
      result = self.observer.update(t, [detection('green')])
    self.assertEqual(result['state'], 'green')
    # A true camera gap still expires identity, even without a worker reset.
    self.assertEqual(self.observer.update(2.3, [detection('green')])['state'], 'unknown')


class TestNightProposals(unittest.TestCase):
  @staticmethod
  def frame(color=(255, 0, 0), reflected=False, background=0):
    rgb = np.full((760, 1344, 3), background, dtype=np.uint8)
    cv2.circle(rgb, (650, 260), 9, color, -1)
    if reflected:
      rgb[:260] = background
    cv2.circle(rgb, (650, 260), 3, (255, 255, 255), -1)
    return rgb

  def test_white_center_retains_red_halo_evidence(self):
    proposals = night_proposals(self.frame())
    self.assertEqual(len(proposals), 1)
    self.assertEqual(proposals[0]['raw'], 'red')

  def test_one_sided_red_reflection_does_not_seed(self):
    self.assertEqual(night_proposals(self.frame(reflected=True)), [])

  def test_white_core_without_color_is_not_signal(self):
    self.assertEqual(night_proposals(self.frame(color=(0, 0, 0))), [])

  def test_night_extension_is_inactive_in_bright_scene(self):
    self.assertEqual(night_proposals(self.frame(background=100)), [])

  def test_yellow_halo_proposes_middle_lamp(self):
    proposals = night_proposals(self.frame(color=(255, 200, 0)))
    self.assertEqual(len(proposals), 1)
    self.assertEqual(proposals[0]['raw'], 'yellow')

  def test_night_green_does_not_grant_startup_green(self):
    proposals = night_proposals(self.frame(color=(0, 255, 0)))
    self.assertTrue(proposals)
    tracker = SignalTracker()
    for t in np.arange(1., 2., .05):
      result = tracker.update(float(t), proposals)
    self.assertEqual(result['state'], 'unknown')


class TestDayProposals(unittest.TestCase):
  @staticmethod
  def frame(state='red', housing=True):
    rgb = np.full((760, 1344, 3), 120, np.uint8)
    if housing:
      # The dark bar joins a large background, so its outer contour is unusable.
      rgb[249:263, 620:672] = 20
      rgb[249:420, 666:1000] = 20
    center = (633, 256) if state == 'red' else (643, 256) if state == 'yellow' else (654, 256)
    cv2.circle(rgb, center, 3, (255, 20, 20) if state == 'red' else (255, 200, 0) if state == 'yellow' else (20, 210, 30), -1)
    return rgb

  def test_yellow_core_proposes_middle_lamp(self):
    self.assertTrue(any(d['raw'] == 'yellow' for d in day_proposals(self.frame('yellow'))))

  def test_locally_supported_lamp_survives_merged_background(self):
    self.assertTrue(any(d['raw'] == 'red' for d in day_proposals(self.frame())))

  def test_colored_dot_without_dark_bar_is_not_enough(self):
    self.assertEqual(day_proposals(self.frame(housing=False)), [])

  def test_large_colored_patch_is_not_a_lamp(self):
    rgb = np.full((760, 1344, 3), 120, np.uint8)
    rgb[200:250, 600:680] = (20, 210, 30)
    self.assertEqual(day_proposals(rgb), [])

  def test_same_housing_day_red_then_green_and_startup_green(self):
    tracker = SignalTracker(daytime_cores=True)
    for t in [1., 1.2, 1.4]:
      result = tracker.process(self.frame(), t)
    self.assertEqual(result['state'], 'red')
    for t in [1.6, 1.8, 2.]:
      result = tracker.process(self.frame('green'), t)
    self.assertEqual(result['state'], 'green')
    unarmed = SignalTracker(daytime_cores=True)
    for t in [1., 1.2, 1.4, 1.6]:
      result = unarmed.process(self.frame('green'), t)
    self.assertEqual(result['state'], 'unknown')

  def test_daytime_experiment_is_not_selected_by_default_worker(self):
    self.assertFalse(SignalTracker().daytime_cores)

  def test_fast_percentile_matches_numpy_for_image_samples(self):
    rng = np.random.default_rng(731)
    for size in [1, 2, 3, 7, 16, 49, 128, 257]:
      raw = rng.integers(0, 256, size, dtype=np.uint8)
      for a in [raw, raw / 255.]:
        for percentile in [0, 50, 70, 80, 85, 100]:
          self.assertAlmostEqual(small_percentile(a, percentile), float(np.percentile(a, percentile)), places=12)


class TestYellowEvidence(unittest.TestCase):
  def test_yellow_lamp_scores_middle_lamp_only(self):
    # Dark housing with a saturated yellow lamp in the middle position.
    img = np.zeros((60, 240, 3), dtype=np.uint8)
    img[10:50, 10:230] = (20, 20, 20)
    cv2.circle(img, (120, 30), 10, (255, 200, 0), -1)
    state, strength, evidence = lamp_evidence(img, [10, 10, 230, 50])
    self.assertEqual(state, 'yellow')
    self.assertGreaterEqual(evidence['yellow_score'], .18)
    self.assertLess(evidence['red_score'], .12)
    self.assertLess(evidence['green_score'], .12)
    self.assertGreaterEqual(strength, .18)

  def test_pale_yellow_sign_is_not_a_lamp(self):
    # A pale, unsaturated yellow patch must not score as a lamp.
    img = np.zeros((60, 240, 3), dtype=np.uint8)
    img[10:50, 10:230] = (20, 20, 20)
    cv2.circle(img, (120, 30), 10, (220, 200, 120), -1)
    state, _, _ = lamp_evidence(img, [10, 10, 230, 50])
    self.assertEqual(state, 'unknown')


if __name__=='__main__':unittest.main()
