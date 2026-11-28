# RC 2 switch mid-drive: manager stall and GM cruise/LKAS fault, 2026-11-29

Turning on `Rc2RemoteControl` from Carrot web during a Traverse drive (parked, disengaged) produced "크루즈 오류 /
차량 재시동 요구됨", then CAN and LKAS errors. Turning the switch off and restarting the car did not help; rebooting
the comma did. Route `0000027a--f0814e0fdd`, segment 32, commit `8b09033b`.

## Recorded sequence (KST)

| Time | Evidence |
| --- | --- |
| 03:16:19 | `param_changes.jsonl`: Rc2RemoteControl 0 -> 1 (web_ui, not engaged). Gear park, 0 km/h. |
| 03:16:19.78 | Last managerState. |
| 03:16:20.29 | manager: `killing controlsd`, `sending signal 2 to controlsd`, `starting python openpilot.tools.joystick.joystickd`. Nothing from manager after this. |
| 03:16:20.28 / 20.39 | Last carControl / last sendcan. card sends only while carControl is alive. |
| 03:16:20.93 | carState.accFaulted; alert "크루즈 오류 / 차량 재시동 요구됨" (0.54 s after the last sendcan). |
| 03:16:27.9 - 03:16:47.5 | Ignition off and on. No new route (loggerd was never restarted), accFaulted again 1.4 s after ignition. |
| 03:17:06 | Switch turned off; manager still stalled. |
| ~03:23 | comma rebooted. |

procLog: the manager (pid 49850) stayed runnable; user CPU stayed at 356.04 s while system CPU rose about 0.78 s per
second (19 s in 24 s). No joystickd child ever appeared and the stopped controlsd stayed a zombie. kswapd and kcompactd
were idle (free 45-67 MB, available ~900 MB). Kernel 4.9.103, Python 3.12.3, default start method fork. This is the
pattern of the [Kona carrot_man restart](kona_manager_restart_20261014.md) and the
[Xiaoge deferred start](xiaoge_onroad_startup.md#deferred-process-launch-correction-2026-10-07): a fork of the live
manager once the drive is running never returns. The exact kernel site is still not recorded.

The mid-drive switch (e9d02691) had only been tried offroad, where it starts just `rc2_joystick`.

## Correction

- `controlsd` spawns when it is started after an RC 2 switch in the same drive (`rc2_drive.switched_onroad`); the
  ignition start still forks as before. `joystickd` and `rc2_joystick` always spawn.
- A spawned process needs seconds before its first message (parked comma 4: joystickd import 2.0 s, controlsd 4.5 s),
  far longer than the ~0.5 s the GM ECM tolerates. card therefore keeps sending an inactive carControl
  (`selfdrive/car/controls_swap_bridge.py`) while a swap is under way: the switch asks for the other mode than the last
  live controls process ran, and the last real carControl was fully inactive. At most 20 s. A controls process that
  stops on its own, or stops while actuating, still leaves card quiet as before.
- The switch now also waits while the controls process actuates with openpilot disengaged (AlwaysLateral steering in a
  driving gear; this car has AlwaysLateral=1), so it never swaps under steering.

Replaying segment 32 through the bridge: card would have sent all 1,100 frames from 03:16:18 to 03:16:29 instead of
328, bridging from 03:16:20.38.

## Not verified

The manager fork hang cannot be reproduced offroad or on a Mac. A swap with spawn and the bridge has not run in the car;
that needs a drive with the switch flipped while parked, then flipped back.
