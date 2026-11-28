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
  far longer than the ~0.5 s the GM ECM tolerates. The swap is now a handshake with card through the
  `Rc2ControlsSwap` param, owned by manager (`process_config._SwitchWhenDisengaged`):
  1. Once openpilot has been disengaged with nothing actuated for 1 s, manager sets the flag. card then sends
     exactly the bridge's inactive carControl, enabled off too (GM sets its ACC active bit from CC.enabled).
  2. On a later manager loop (>= 0.2 s after the write), if still settled, manager stops the old process and spawns
     the new one. The state advances once per loop (`rc2_drive.update`); process predicates only read it.
     Re-engaging, AlwaysLateral steering again, or flipping the switch back meanwhile cancels.
  3. manager clears the flag when a controls process answers in the new mode (controlsState debugState), or after
     20 s. Flipping back during the gap starts the reverse swap with the flag still set.
  While the flag is set and carControl is missing, card sends the last applied carControl made inactive
  (`selfdrive/car/controls_swap_bridge.py`), at most 20 s. Without the flag nothing changes: a controls process that
  stops on its own, also while manager is still waiting out the settle time, leaves card quiet as before.
- "Actuated" includes AlwaysLateral steering with openpilot disengaged (this car has AlwaysLateral=1): manager reads
  the controls process's own carControl request, so the switch waits until steering stops (usually park).

A first version keyed card on the raw switch value; Codex review found it could miss a swap flipped back within
carControl's 0.1 s liveness, bridge a crash while manager was still waiting, and race steering resuming between
manager's check and the stop. The flag handshake replaces it. A second review found the swap guard kept
CC.enabled (GM GasRegenCmdActive stayed 1) and that predicates advancing the state could split one loop; both fixed.

Replaying segment 32 through the bridge (flag assumed set one loop before the stop at 03:16:20.29): card sends
every frame through 03:16:29, bridging from 03:16:20.38, where the old code stopped.

## Not verified

The manager fork hang cannot be reproduced offroad or on a Mac. A swap with spawn and the bridge has not run in the car;
that needs a drive with the switch flipped while parked, then flipped back.
