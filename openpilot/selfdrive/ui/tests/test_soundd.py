from openpilot.cereal import car
from openpilot.cereal import messaging
from openpilot.cereal.messaging import SubMaster, PubMaster
from openpilot.selfdrive.ui.soundd import (
  SELFDRIVE_STATE_TIMEOUT,
  VOICE_ALERTS,
  Soundd,
  check_selfdrive_timeout_alert,
  resolve_sound_path,
  sound_list,
  dm_warning_volume,
)

import os
import time
import wave
import numpy as np
import pytest
from types import SimpleNamespace

from openpilot.common.basedir import BASEDIR

AudibleAlert = car.CarControl.HUDControl.AudibleAlert


class _SoundSubMaster:
  def __init__(self, countdown, *, selfdrive_updated=False, carrot_updated=True,
               alert=AudibleAlert.none, alert_type=""):
    self.updated = {"selfdriveState": selfdrive_updated, "carrotMan": carrot_updated}
    self.services = {
      "selfdriveState": SimpleNamespace(alertSound=SimpleNamespace(raw=alert), alertType=alert_type),
      "carrotMan": SimpleNamespace(leftSec=countdown),
    }

  def __getitem__(self, service):
    return self.services[service]


class TestSoundd:
  @pytest.mark.parametrize('name', ['driverDistracted', 'driverUnresponsive'])
  @pytest.mark.parametrize('volume', [0., 0.05, 0.69, 0.7, 0.85, 1., 1.5])
  @pytest.mark.parametrize('stage', [2, 3])
  def test_dm_warning_gain_reaches_pcm_even_with_user_mute(self, name, volume, stage):
    soundd = Soundd.__new__(Soundd)
    alert = AudibleAlert.promptDistracted if stage == 2 else AudibleAlert.warningImmediate
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = volume
    samples = np.array([0.1, -0.3, 0.2, -0.4], dtype=np.float32)
    soundd.loaded_sounds = {alert: samples}
    # Voice-only mode (2026-12-12): the DM warning sounds no longer reach the
    # speaker through get_audible_alert, so route the alert directly here to
    # test the DM gain math in get_sound_data.
    soundd.update_alert(alert, f'{name}{stage}/permanent')
    expected = max(0.7, volume) if stage == 2 else 1.
    np.testing.assert_allclose(soundd.get_sound_data(4), samples * expected)

  @pytest.mark.parametrize('adjust,current_volume,expected', [
    (1.0, 0.1, 0.7),   # quiet cabin: voice floor applies
    (2.0, 0.2, 1.0),   # adjust 200 reaches full scale, capped
    (0.5, 0.05, 0.35), # floor scales with the user's adjust
    (0.0, 0.0, 0.0),   # adjust 0 still mutes the voice
    (1.0, 0.9, 0.9),   # loud cabin: ambient gain above the floor wins
  ])
  def test_voice_alert_gain_floor(self, adjust, current_volume, expected):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = current_volume
    soundd.soundVolumeAdjust = adjust
    soundd.loaded_sounds = {AudibleAlert.laneChange: np.ones(4, dtype=np.float32)}
    soundd.update_alert(AudibleAlert.laneChange)
    np.testing.assert_allclose(soundd.get_sound_data(4), expected)

  @pytest.mark.parametrize('volume', [0., 0.2, 0.9, 1.5])
  @pytest.mark.parametrize('alert', [AudibleAlert.promptDistracted, AudibleAlert.warningImmediate, AudibleAlert.prompt])
  def test_non_dm_sounds_keep_normal_volume(self, volume, alert):
    assert dm_warning_volume(alert, '', volume) == volume
    assert dm_warning_volume(alert, 'controlsMismatch/immediateDisable', volume) == volume
    assert dm_warning_volume(alert, 'driverDistracted1/permanent', volume) == volume

  @pytest.mark.parametrize("check", ["overtakeLeftCheck/warning", "overtakeReturnCheck/warning"])
  def test_blindspot_prompt_interrupts_mirror_check_with_same_wav(self, check):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert, soundd.current_alert_type = AudibleAlert.none, ""
    soundd.current_sound_frame, soundd.current_volume = 0, .2
    soundd.loaded_sounds = {AudibleAlert.prompt: np.ones(4, dtype=np.float32)}
    for name in (check, "laneChangeBlocked/warning"):
      soundd.update_alert(AudibleAlert.prompt, name)
      np.testing.assert_allclose(soundd.get_sound_data(4), .2)
      soundd.update_alert(AudibleAlert.prompt, name)
      np.testing.assert_allclose(soundd.get_sound_data(4), 0.)

  def test_reused_wav_and_navigation_do_not_inherit_dm_gain(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {AudibleAlert.promptDistracted: np.ones(4, dtype=np.float32)}
    soundd.current_volume = 0.1
    soundd.carrot_count_down = 100
    soundd.update_alert(AudibleAlert.promptDistracted, 'driverDistracted2/permanent')
    soundd.update_alert(AudibleAlert.none)
    # Still finish the existing sound using its original DM floor.
    np.testing.assert_allclose(soundd.get_sound_data(4), .7)
    # The same wav arriving as a different event still drops the DM gain;
    # only the countdown-derived promptDistracted (leftSec 11) plays.
    soundd.update_alert(AudibleAlert.promptDistracted, '')
    assert soundd.current_alert_type == ''
    np.testing.assert_allclose(soundd.get_sound_data(4), .1)

  def test_countdown_reacts_to_carrot_man_update_without_selfdrive_update(self):
    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 100
    soundd.current_alert = AudibleAlert.none
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {AudibleAlert.audio10: [0] * 10}

    soundd.get_audible_alert(_SoundSubMaster(10))

    assert soundd.carrot_count_down == 10
    # Countdown beeps are back (2026-12-16, user request).
    assert soundd.current_alert == AudibleAlert.audio10
    assert soundd.current_alert_type == "carrotCountdown"

  def test_countdown_reset_allows_same_number_for_next_camera(self):
    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 5
    soundd.current_alert = AudibleAlert.audio5
    soundd.current_sound_frame = 10
    soundd.loaded_sounds = {AudibleAlert.audio5: [0] * 10}

    soundd.get_audible_alert(_SoundSubMaster(100))
    assert soundd.carrot_count_down == 100
    assert soundd.current_alert == AudibleAlert.none

    soundd.get_audible_alert(_SoundSubMaster(5))
    assert soundd.carrot_count_down == 5
    assert soundd.current_alert == AudibleAlert.audio5
    assert soundd.current_sound_frame == 0

  def test_countdown_endpoints_play_but_dm_prompt_stays_silent(self):
    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 100
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = 0.1
    soundd.soundVolumeAdjust = 1.0
    soundd.loaded_sounds = {
      AudibleAlert.promptDistracted: np.ones(4, dtype=np.float32),
      AudibleAlert.longDisengaged: np.ones(4, dtype=np.float32),
    }

    # leftSec 11 and 0 are part of the countdown sequence.
    soundd.get_audible_alert(_SoundSubMaster(11))
    assert soundd.current_alert == AudibleAlert.promptDistracted
    # Countdown beeps get the voice gain floor, not the ambient gain.
    np.testing.assert_allclose(soundd.get_sound_data(4), .7)
    soundd.current_sound_frame = 4
    soundd.get_audible_alert(_SoundSubMaster(0))
    assert soundd.current_alert == AudibleAlert.longDisengaged

    # The same promptDistracted wav from a DM event stays silent
    # (voice-only mode); only the countdown-derived one plays.
    soundd.current_sound_frame = 4
    soundd.get_audible_alert(_SoundSubMaster(
      100, selfdrive_updated=True,
      alert=AudibleAlert.promptDistracted, alert_type='driverDistracted2/permanent'))
    assert soundd.current_alert == AudibleAlert.none

  def test_countdown_beep_does_not_cut_voice(self):
    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 100
    soundd.current_alert = AudibleAlert.laneChange
    soundd.current_alert_type = 'audioLaneChange/warning'
    soundd.current_sound_frame = 0
    soundd.current_volume = 0.1
    soundd.soundVolumeAdjust = 1.0
    soundd.loaded_sounds = {
      AudibleAlert.laneChange: np.ones(48000, dtype=np.float32),
      AudibleAlert.audio5: np.ones(4, dtype=np.float32),
      AudibleAlert.audio4: np.ones(4, dtype=np.float32),
    }
    # A leftSec change while the voice wav is still playing is
    # discarded (not deferred): the voice keeps the channel and the
    # tracker advances so the same number never plays late.
    soundd.current_sound_frame = 1000
    soundd.get_audible_alert(_SoundSubMaster(5))
    assert soundd.carrot_count_down == 5
    assert soundd.current_alert == AudibleAlert.laneChange
    assert soundd.current_sound_frame == 1000
    # Once the voice has finished, the next countdown number plays.
    soundd.current_sound_frame = 48000
    soundd.get_audible_alert(_SoundSubMaster(4))
    assert soundd.current_alert == AudibleAlert.audio4
    assert soundd.current_alert_type == "carrotCountdown"

  def test_voice_alert_still_interrupts_countdown_and_voice(self):
    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 5
    soundd.current_alert = AudibleAlert.audio5
    soundd.current_alert_type = "carrotCountdown"
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {
      AudibleAlert.audio5: np.ones(4, dtype=np.float32),
      AudibleAlert.laneChange: np.ones(4, dtype=np.float32),
      AudibleAlert.stopStop: np.ones(4, dtype=np.float32),
    }
    # Voice arriving over a countdown beep switches immediately.
    soundd.get_audible_alert(_SoundSubMaster(
      5, selfdrive_updated=True,
      alert=AudibleAlert.laneChange, alert_type='audioLaneChange/warning'))
    assert soundd.current_alert == AudibleAlert.laneChange
    # A new voice/safety alert still interrupts a playing voice.
    soundd.get_audible_alert(_SoundSubMaster(
      5, selfdrive_updated=True,
      alert=AudibleAlert.stopStop, alert_type='audioStopStop/warning'))
    assert soundd.current_alert == AudibleAlert.stopStop

  def test_speed_bump_voice_passes_voice_only_filter(self):
    # "방지턱 조심" (AudibleAlert.stopping) stays a spoken alert, so the
    # voice-only filter lets it through alongside the countdown beeps.
    assert AudibleAlert.stopping in VOICE_ALERTS
    assert sound_list[AudibleAlert.stopping][0] == "audio_speed_bump.wav"

    soundd = Soundd.__new__(Soundd)
    soundd.carrot_count_down = 100
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {AudibleAlert.stopping: np.ones(4, dtype=np.float32)}
    soundd.get_audible_alert(_SoundSubMaster(
      100, selfdrive_updated=True,
      alert=AudibleAlert.stopping, alert_type='audioSpeedBump/warning'))
    assert soundd.current_alert == AudibleAlert.stopping

  def test_missing_sound_asset_falls_back_to_english_prompt(self, tmp_path):
    sound_dir = tmp_path / "sounds"
    fallback_dir = tmp_path / "sounds_eng"
    sound_dir.mkdir()
    fallback_dir.mkdir()
    prompt_path = fallback_dir / "prompt.wav"
    prompt_path.touch()

    assert resolve_sound_path(str(sound_dir), str(fallback_dir), "missing.wav") == str(prompt_path)

  def test_radar_alert_sound_assets(self):
    # radarCutin is now its own voice ("앞에 차 조심", 2026-12-11), no longer
    # the Wayon prompt tone; systemReady still uses the prompt tone.
    expected = {
      AudibleAlert.radarCutin: ("audio_radar_cutin.wav", 1.309),
      AudibleAlert.systemReady: ("prompt.wav", 0.356),
    }
    sound_dir = os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "sounds_eng")

    for alert, (filename, duration) in expected.items():
      assert sound_list[alert][:2] == (filename, 1)
      with wave.open(os.path.join(sound_dir, filename), "rb") as sound:
        assert sound.getnchannels() == 1
        assert sound.getsampwidth() == 2
        assert sound.getframerate() == 48000
        assert abs(sound.getnframes() / sound.getframerate() - duration) < 0.001

  def test_ready_chime_plays_once_and_warning_interrupts_it(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_alert_type = ''
    soundd.current_sound_frame = 0
    soundd.current_volume = 0.2
    soundd.loaded_sounds = {
      AudibleAlert.systemReady: np.ones(4, dtype=np.float32),
      AudibleAlert.warningImmediate: np.ones(4, dtype=np.float32),
    }
    soundd.update_alert(AudibleAlert.systemReady, 'systemReady/permanent')
    soundd.update_alert(AudibleAlert.none)
    np.testing.assert_allclose(soundd.get_sound_data(4), .2)
    np.testing.assert_allclose(soundd.get_sound_data(4), 0.)
    soundd.update_alert(AudibleAlert.none)
    soundd.update_alert(AudibleAlert.systemReady, 'systemReady/permanent')
    soundd.get_sound_data(1)
    soundd.update_alert(AudibleAlert.warningImmediate, 'driverDistracted3/permanent')
    np.testing.assert_allclose(soundd.get_sound_data(4), 1.)

  def test_completed_one_shot_alert_returns_to_none(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.radarCutin
    soundd.current_sound_frame = 10
    soundd.loaded_sounds = {AudibleAlert.radarCutin: [0] * 10}

    soundd.update_alert(AudibleAlert.none)

    assert soundd.current_alert == AudibleAlert.none
    assert soundd.current_sound_frame == 0

  def test_unsupported_alert_is_ignored(self):
    soundd = Soundd.__new__(Soundd)
    soundd.current_alert = AudibleAlert.none
    soundd.current_sound_frame = 0
    soundd.loaded_sounds = {}

    soundd.update_alert(AudibleAlert.radarStationaryLead)

    assert soundd.current_alert == AudibleAlert.none

  def test_check_selfdrive_timeout_alert(self):
    sm = SubMaster(['selfdriveState'])
    pm = PubMaster(['selfdriveState'])

    for _ in range(100):
      cs = messaging.new_message('selfdriveState')
      cs.selfdriveState.enabled = True

      pm.send("selfdriveState", cs)

      time.sleep(0.01)

      sm.update(0)

      assert not check_selfdrive_timeout_alert(sm)

    for _ in range(SELFDRIVE_STATE_TIMEOUT * 110):
      sm.update(0)
      time.sleep(0.01)

    assert check_selfdrive_timeout_alert(sm)

  # TODO: add test with micd for checking that soundd actually outputs sounds

