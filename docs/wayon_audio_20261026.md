# Wayon audio replacement

Source: `leehyuk1108/Wayon`, `codex/my-traverse-source` at
`da8cda353ec2a16bcc6d3d870f54137b809af3ff`, inspected on 2026-10-26.
The local source is `~/Documents/sunnypilot/selfdrive/assets/sounds/`.
Every imported file was compared byte-for-byte with its pinned Git blob,
not just the possibly modified working tree. The source root MIT license
is identical to this repository's retained `LICENSE` (Comma.ai, Inc., 2018).

The user explicitly selected non-verbal Wayon tones for **all** existing
sounds, including Carrot-only countdown, lane-change and auto-hold speech.
This supersedes the partial official-audio refresh from 2026-10-25.
No Wayon event, monitoring, vehicle-control or volume policy is imported.

## Mapping

Existing filenames remain compatible with soundd, web playback, NNFF notices
and reboot audio. All 114 previous WAVs are replaced, with 12 additional copies
to make the three language directories identical: 42 names per directory,
126 files total, from 11 unmodified Wayon WAVs. No old spoken WAV remains in
`sounds`, `sounds_eng` or `sounds_chs`. Changing language still works but no
longer changes spoken wording because these assets are all non-verbal.

| Target(s) | Wayon source |
| --- | --- |
| All 11 original Wayon filenames | Same named source, including distinct tizi engage/disengage |
| `audio_stopstop.wav` | `warning_immediate.wav` |
| `audio_engage.wav`, `tici_engaged.wav` | `engage.wav` |
| `audio_disengage.wav`, `tici_disengaged.wav` | `disengage.wav` |
| `audio_traffic_error.wav` | `refuse.wav` |
| `audio_car_watchout.wav`, `audio_speed_down.wav`, `radar_cutin.wav`, `Wazealert.wav`, `Wazealert2.wav` | `prompt.wav` |
| `traffic_sign_green.wav`, `nnff.wav` | `prompt_single_high.wav` |
| `audio_auto_hold.wav`, `audio_stopping.wav`, `audio_turn.wav`, `audio_turn2.wav`, `audio_lane_change.wav`, `audio_lanechange.wav`, `reverse_gear.wav`, `traffic_sign_changed.wav` | `prompt_single_low.wav` |
| `audio_1.wav` through `audio_10.wav` | `prompt_single_low.wav` |

The countdown now gives a tone rather than speaking the remaining number.
The zero-count event still selects its existing long-disengage sound. Its
trigger/reset timing has not changed. `stopStop`, including FCW/AEB users,
now plays the urgent Wayon tone, not a spoken "stop stop" phrase.

## Exception: lane-change voice (2026-12-11)

`audio_lane_change.wav` is no longer a Wayon tone. On 2026-12-11 the user
reported that the lane-change notification shows but no voice guidance
comes out, and asked to hear the assistant's own voice on the comma. The
file is now a custom voice saying "차선변경 합니다" (48 kHz mono PCM16,
identical in `sounds`, `sounds_eng` and `sounds_chs`). It was first
recorded in the assistant's Aria voice, then re-recorded in the brighter
voice the user picked ("호기심 많은 빗방울", 1.56 s).
`wayon_audio.json` records it as a self-mapped custom source and the
asset test allows this one exception. The trigger
itself (desire flip in `update_auto_overtake_events`, all automatic
changes except the driver's own lever change) is unchanged.

## Exception: collision + blindspot voices (2026-12-11)

While doing the voice work the user asked to change two more alerts the
same way, in the same voice ("호기심 많은 빗방울"):

- `audio_stopstop.wav` now says "브레이크 브레이크" (1.64 s). It is the
  FCW/AEB collision warning (`AudibleAlert.stopStop`, `soundd.py`),
  previously the urgent Wayon `warning_immediate` tone. The 2026-10-26
  note above ("`stopStop` ... plays the urgent Wayon tone, not a spoken
  phrase") is superseded by this change.
- `audio_car_watchout.wav` now says "옆 차 조심하세요" (1.64 s). It is
  the blindspot warning (`AudibleAlert.bsdWarning`, e.g.
  `EventName.laneChangeBlocked`), previously the Wayon `prompt` tone.

Both are 48 kHz mono PCM16, identical in `sounds`, `sounds_eng` and
`sounds_chs`, self-mapped custom sources in `wayon_audio.json`, and
allowed by the asset test. Triggers are unchanged; only the sound files
changed.

## Exception: speed-camera voice (2026-12-11)

`audio_speed_down.wav` now says "앞에 카메라 있어요" (2.07 s, calm,
recorded at speed 97 in the same "호기심 많은 빗방울" voice). It is
wired to a new one-per-camera warning: `EventName.audioSpeedCamera`
(`log.capnp` @147) → `AudibleAlert.speedDown`, fired by
`SelfdriveD._update_speed_camera_voice` when `carrotMan.xSpdDist` comes
within 500 m of a camera — the same SDI data the camera slowdown uses,
so the voice fires exactly when the car is about to slow for a camera.
A latch keeps it to once per camera and resets when the target clears.
Section-control zones (type 4) and speed bumps (type 22) are excluded.
The previously unassigned `AudibleAlert.speedDown` is now used, and the
file is a self-mapped custom source in `wayon_audio.json`, allowed by
the asset test. The remaining sounds stay Wayon tones; the 2026-10-26
non-verbal selection is otherwise unchanged.

## Exception: speed-bump voice (2026-12-11)

`audio_speed_bump.wav` now says "방지턱 조심" (1.54 s, calm, recorded
at speed 97 in the same "호기심 많은 빗방울" voice). It is wired to a
new one-per-bump warning: `EventName.audioSpeedBump` (`log.capnp` @148)
→ `AudibleAlert.stopping`, fired by
`SelfdriveD._update_speed_bump_voice` when `carrotMan.xSpdDist` comes
within 150 m of a speed bump (type 22) — the same SDI data the bump
slowdown uses, so the voice fires a few seconds before the car starts
slowing for the bump. A latch keeps it to once per bump and resets when
the target clears. The previously unassigned `AudibleAlert.stopping` is
now used, and the file is a self-mapped custom source in
`wayon_audio.json`, allowed by the asset test. Like the camera voice, it
needs the camera speed control (autoNaviSpeedCtrlMode >= 2) on and a
non-highway road for the SDI data to arrive at all.

## Exception: red-stop voice (2026-12-11)

`audio_signal_stop.wav` now says "신호 정지" (1.46 s, firm and clear,
recorded at speed 105 in the same "호기심 많은 빗방울" voice). The user
corrected the wording from the provisional "빨간불 정지". It is wired
to a new one-per-stop warning: `EventName.audioSignalStop` (`log.capnp`
@149) → `AudibleAlert.trafficError`, fired from the stop-preparation
path in `carrot_functions.py` when the stop plan becomes a red stop —
either the preparation enters as red, or a yellow preparation hands
over to red. It replaces the generic traffic-sign beep for red stops
(the yellow voice already did the same for yellow entry). A latch
keeps it to once per stop sequence and clears when the preparation
ends, so it never repeats while waiting at the light and announces
again at the next red stop. The previously unassigned
`AudibleAlert.trafficError` is now used, and the file is a self-mapped
custom source in `wayon_audio.json`, allowed by the asset test.

## Exception: cut-in voice (2026-12-11)

`audio_radar_cutin.wav` now says "앞에 차 조심" (1.88 s, clear and
cautionary, recorded at speed 103 in the same "호기심 많은 빗방울"
voice). The user chose this final wording; the provisional "끼어드는
차 조심하세요" was re-recorded. No new event was needed: the existing
`EventName.radarCutin` → `AudibleAlert.radarCutin` path (cut-in
detection in `cutin_alert.py`, fired once per newly detected cut-in
vehicle) now plays this voice instead of the Wayon `prompt` tone. The
soundd count stays 1, so one cut-in rings once even if the vehicle
stays alongside; a different vehicle cutting in rings again. The file
is a self-mapped custom source in `wayon_audio.json`, allowed by the
asset test.

`openpilot/selfdrive/assets/sounds/wayon_audio.json` records the complete
mapping, source commit, SHA256, byte lengths and PCM properties. Every file
is a nonempty mono PCM16/48 kHz WAV, not a Git LFS pointer.

## Playback and preserved behavior

- Event conditions, priorities, repeat counts, timeout warnings, countdown
  dispatch, language selection and alert interruption rules are unchanged.
- Automatic volume (`SoundVolumeAdjust=-1`), engagement volume and DM stage
  2/3 gain floors remain unchanged. Waveform amplitude and duration do change;
  unchanged software gain does not imply identical acoustic loudness.
- `trafficStopping` remains silent with the existing two-line screen event.
  Replacing `audio_stopping.wav` does not reconnect it to that event.
- Wayon `prompt.wav` lasts 0.356 seconds; the reboot helper retains its
  0.150-second silent lead-in (0.506 seconds total).
- Web playback revalidates each WAV on its first use per page instead of
  forcing an old HTTP cache entry. The existing decoded-buffer cache remains,
  so repeated alerts do not repeatedly download. Reload an already open web
  page after deployment; an existing page's decoded buffers are not hot-swapped.
- A pre-existing PCM buffer-boundary bug was reproduced during verification:
  the cursor and completed-loop count were not advanced inside a callback,
  so the tail could repeat beyond a one-shot's end or corrupt a loop boundary.
  Advance these two counters at the boundary without changing repeat policy,
  gain, alert selection or scheduling. No Wayon player implementation is copied.

## Verification scope

The asset suite checks every target hash, complete three-language coverage,
WAV decoding, production C3/C4 asset loading and exact gain-scaled PCM.
It runs the production loader/callback methods in an isolated namespace,
without opening audio hardware, creating native Params or publishing IPC.
4096-frame callback blocks cover three clip lengths for every mapped alert,
including exact one-shot silence and continuous repeat boundaries. Real-wave
DM minimum gains and urgent interruption are also checked.

The accompanying volume, reboot and alert-presentation regressions check that
automatic gain and the silent stopping event survive this replacement.
This is local code/PCM validation, not speaker listening, road validation or
proof of installation. Git publication and device deployment are separate.

Local verification on 2026-10-26: 509 Python tests and 1,212 subtests passed;
three pre-existing missing-plugin configuration warnings remain. New asset
tests execute the production methods without native messaging imports; the
device-only `test_soundd.py` suite is not counted as a native device pass.
Ruff and diff checks pass. All soundd AST outside the four-line PCM boundary
correction is identical to the baseline, including gains and dispatch logic.
Seven web sound/volume tests and the web build also pass, including cache
revalidation, decoded-buffer reuse and recovery after a failed asset fetch.
