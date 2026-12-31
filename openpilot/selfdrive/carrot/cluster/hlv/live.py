"""What the HLV cluster is told besides the state of our other layouts (Hyuk's cluster_live._with_ffsd, _with_launch and _steer_assist).

Not a copied file (tools/sync_hlv.py).
"""
from __future__ import annotations

from dataclasses import replace
import math
import time

from cluster_route_replay import safe_get
from hlv import cluster_ffsd_world
from hlv.cluster_ffsd_cars import CAMERA_LAG_S
from hlv.cluster_lanes import navi_lanes
from hlv.cluster_layout2 import gear_letter, route_guiding
from hlv.cluster_sport import launch_input

INVALID_S = 0.3
PLACED_S = 0.1      # the cars that are placed from the road camera's picture are told of this often


class HlvInputs:
  def __init__(self) -> None:
    self.reader = cluster_ffsd_world.Reader()
    self.vouched: dict = {}
    self.told = False
    self.placed_at = -math.inf

  def add(self, source, state):
    """source: the OpenpilotLiveSource with a carState that is alive."""
    now, camera = time.monotonic(), source.parser.gm_camera
    stamps = source.sm.logMonoTime
    objects, camera.trail = tuple(camera.trail or ()), []
    objects += self._placed(state, now)
    try:
      # the ground goes by as fast as the panel's speed says, which asks no more than that carState comes
      told = self.reader.read(lambda name: source.sm[name] if name == "carState" and source._service_alive(name) else source._ar_service(name),
                              lambda name: stamps.get(name) or 0, now, objects, source._service_valid("carState"))
      unread = self.reader.unread
    except Exception as exc:        # the road goes by the state alone
      told, unread = None, exc
    if unread is not None and not self.told:
      self.told = True
      print(f"HLV cluster: the messages cannot be read: {unread}", flush=True)
    car_state = source.sm["carState"]
    navi = source.sm["carrotMan"] if source._service_alive("carrotMan") else None
    state = replace(state, ffsd=told, steer_assist=steer_assist(source, car_state, state.gear_text), launch=self._launch(source, car_state),
                    guiding=route_guiding(navi), navi_lanes=navi_lanes(navi) if navi is not None else None)
    return replace(state, **self._shown(source, state, now))

  def _placed(self, state, now: float) -> tuple:
    """The cars placed from the picture on a car that reports none itself (cluster_camera_cars): where they are now."""
    if now - self.placed_at < PLACED_S:
      return ()
    placed = tuple((one.object_id, now + CAMERA_LAG_S, one) for one in state.camera_objects or () if one.estimated)
    if placed:
      self.placed_at = now
    return placed

  def _shown(self, source, state, now: float) -> dict:
    """Who steers and who keeps the distance is only known as long as they say so and vouch for it. For a moment without that it is as
    they had it last; what a message says that is not valid is never shown."""
    shown: dict = {}
    cruise = "off" if state.cruise_display_state == "engaged" else state.cruise_display_state
    for services, nobody in ((("selfdriveState",), {"cruise_display_state": cruise}), (("carControl",), {"lfa_active": None}),
                             (("carState", "carControl", "selfdriveState"), {"steer_assist": "off"}),
                             (("selfdriveState", "carControl", "carOutput"), {"long_actuator": "none", "long_actuator_level": 0.0})):
      told_by = [name for name in services if name in source.services]
      if all(source._service_alive(name) and source._service_valid(name) for name in told_by):
        self.vouched[services] = now, {name: getattr(state, name) for name in nobody}
        continue
      at, last = self.vouched.get(services, (-math.inf, nobody))
      shown |= last if now - at <= INVALID_S and all(map(source._service_alive, told_by)) else nobody
    return shown

  @staticmethod
  def _launch(source, car_state):
    """What the sport screen times and shows."""
    stamp = source.sm.logMonoTime.get("carState")
    if not stamp or not source._service_valid("carState"):
      return None
    return launch_input(car_state, stamp / 1e9, source.parser.launch_car, source._ar_service("livePose"),
                        bool(getattr(source.parser, "selfdrive_enabled", False)))


def steer_assist(source, car_state, gear_text: str | None) -> str:
  """"on" while openpilot steers, engaged or by Always Lateral, also while it only waits for the car to move off again; "ready" while
  it could be engaged or is held back (too slow, a steering fault); else "off"."""
  selfdrive = source.sm["selfdriveState"] if source._service_alive("selfdriveState") else None
  control = source.sm["carControl"] if source._service_alive("carControl") else None
  if bool(safe_get(control, "latActive", False)):
    return "on"
  enabled = bool(safe_get(selfdrive, "enabled", False))
  always = bool(safe_get(car_state, "alwaysLateral", False)) and gear_letter(gear_text) not in ("", "P", "R", "N")
  allowed = (enabled or always) and bool(safe_get(car_state, "latEnabled", False))
  fault = any(bool(safe_get(car_state, name, False)) for name in ("steerFaultTemporary", "steerFaultPermanent", "lateralSensorsNotReady"))
  if control is not None and allowed and not fault and bool(safe_get(car_state, "standstill", False)):
    return "on"
  return "ready" if enabled or allowed or bool(safe_get(selfdrive, "engageable", False)) else "off"
