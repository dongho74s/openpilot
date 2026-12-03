"""Radar cues on the Navdy vehicles (user request 2026-12-03, "레이더로 나브디에 띄울 만한 것 싹 다"). Display only:
nothing here is published or read by control.

Runs after the vehicle overlay and the camera annotation, before settle_overlaps:
 - a car radard lists as cutting into our lane (radarState.leadsCutIn) gets colorRole 3 (HUD v192 yellow, older HUDs
   grey). Traverse logs 11/30-12/3, 140 min moving: 51 of 66 such cars became the lead within 6 s, 0.55 s after the
   flag (median);
 - the lead is drawn grey (colorRole 0) while the radar rates its cut-out potential (0x475, slot 1) CUT_OUT_MIN or more:
   189 of 241 such moments were followed by another lead within 6 s (median 0.4 s);
 - the nearest car ahead of the lead in our lane that brakes at BRAKE_MPS2 or harder gets its brake lamps lit (any
   sprite can show them): 26 such moments (0.24/min), 17 followed by the lead itself braking within 4 s, a median
   1.0 s later;
 - a vehicle the radar calls stopped (DynProp 2: was moving, now stands) 60-150 m ahead in our path (within 2.0 m of it,
   2.5 m once confirmed) for STOPPED_CONFIRM_S, at 43 km/h or more, is drawn with its brake lamps lit: where it is up to
   the 77 m the HUD road reaches, at the road's end beyond; an entry already drawn there (the camera saw it) gets the
   lamps instead. Kept STOPPED_HOLD_S after the radar loses it. The first rule (80 m+, 1.8 m, 0.5 s without gaps)
   would have shown 2 sightings for 0.4 s in the 11/30-12/3 logs; this one 3 for 5.4 s, 2 of them queues we then
   stopped in (user 2026-12-03: "넓혀서 반영");
 - radarBlocked is sent while the radar's sensor-blocked bit has been set RADAR_BLOCKED_HOLD (never seen in the logs).
Oncoming vehicles get facing 'front' earlier, in VehicleOverlay.update (HUD v192 draws them from the front, headlights on).
"""
from __future__ import annotations

import math
from typing import Any

from openpilot.selfdrive.navdy.display import (
  MAX_DISTANCE_M, RADAR_TO_CAMERA_M, camera_x, drawing_path_y_at, finite_float, navdy_vehicle_view, rounded,
)
from openpilot.selfdrive.navdy.vehicles import CAMERA_TRACK_ID_BASE, vehicle_lane, vehicle_yaw

CUT_IN_ROLE = 3
CUT_OUT_MIN = 0.2
# Lead's lead braking: the car must be a radar car of our lane (|dPath| < LANE_HALF_WIDTH_M) at least AHEAD_MIN_M beyond
# the lead and decelerating at BRAKE_MPS2 or harder (radard's aLeadK); the lamps stay lit BRAKE_HOLD_S after that.
LANE_HALF_WIDTH_M = 1.8
AHEAD_MIN_M = 3.0
BRAKE_MPS2 = -2.0
BRAKE_HOLD_S = 1.0
STOPPED_DYN = 2
STOPPED_MIN_M = 60.0
STOPPED_MAX_M = 150.0
STOPPED_MIN_EGO_MPS = 12.0
STOPPED_CONFIRM_S = 0.3
STOPPED_GAP_S = 0.6        # a sighting goes on across radar gaps this long
STOPPED_HOLD_S = 1.0       # a confirmed one is drawn this long past its last sighting
STOPPED_HALF_WIDTH_M = 2.0  # lateral offset from our path to start a sighting (camera frame, after radar alignment)
STOPPED_KEEP_WIDTH_M = 2.5  # and to keep a confirmed one
STOPPED_TRACK_ID_BASE = 950000
STOPPED_DRAW_M = MAX_DISTANCE_M - RADAR_TO_CAMERA_M - 1.5   # radar dRel whose camera distance is just inside the drawn road
GEOMETRY_GATE_M = 2.5
GEOMETRY_GATE_FRACTION = 0.08
GEOMETRY_LATERAL_M = 1.2


def _lead_values(lead: Any) -> tuple[int, float, float] | None:
  """(radarTrackId, dRel, lateral right-positive) of a valid radar lead, else None."""
  if lead is None or not bool(getattr(lead, 'status', False)):
    return None
  ident = int(finite_float(getattr(lead, 'radarTrackId', -1), -1))
  distance = finite_float(getattr(lead, 'dRel', None), math.nan)
  lateral = -finite_float(getattr(lead, 'yRel', None), math.nan)
  if not math.isfinite(distance) or not math.isfinite(lateral):
    return None
  return ident, distance, lateral


def _matches(vehicle: dict, ident: int, distance: float, lateral: float) -> bool:
  """The navVehicles entry is this radar lead: same radar id, or (other id spaces) the same place."""
  track = vehicle.get('trackId', -1)
  if vehicle.get('source') == 'radar' and 0 <= ident == track and track < CAMERA_TRACK_ID_BASE:
    return True
  return (abs(finite_float(vehicle.get('distanceM'), math.inf) - distance) <= max(GEOMETRY_GATE_M, distance * GEOMETRY_GATE_FRACTION)
          and abs(finite_float(vehicle.get('lateralM'), math.inf) - lateral) <= GEOMETRY_LATERAL_M)


class RadarCues:
  def __init__(self):
    self.braking: dict[int, float] = {}   # radarTrackId -> last time it met the braking test
    self.stopped: dict[int, dict] = {}    # raw radar id -> this sighting (first/last seen, confirmed, distance, offset)

  def clear(self) -> None:
    self.braking.clear()
    self.stopped.clear()

  def apply(self, payload: dict, radar_state: Any, raw: dict | None, model: Any, *, now: float, v_ego: float,
            radar_alignment: Any = None) -> None:
    if raw is not None and raw.get('blocked'):
      payload['radarBlocked'] = True
    vehicles = payload.get('navVehicles')
    if not isinstance(vehicles, list) or radar_state is None:
      self.clear()
      return
    lead_one = _lead_values(getattr(radar_state, 'leadOne', None))
    self._cut_in(vehicles, radar_state)
    self._cut_out(vehicles, lead_one, raw)
    self._lead_ahead_braking(vehicles, radar_state, lead_one, now)
    self._stopped_far(payload, vehicles, raw, model, now, v_ego, radar_alignment)

  @staticmethod
  def _cut_in(vehicles: list, radar_state: Any) -> None:
    for lead in getattr(radar_state, 'leadsCutIn', ()) or ():
      values = _lead_values(lead)
      if values is None:
        continue
      for vehicle in vehicles:
        if vehicle.get('colorRole') == 0 and _matches(vehicle, *values):
          vehicle['colorRole'] = CUT_IN_ROLE
          break

  @staticmethod
  def _cut_out(vehicles: list, lead_one: tuple | None, raw: dict | None) -> None:
    if lead_one is None or raw is None or raw.get('cutOut1') is None or raw['cutOut1'] < CUT_OUT_MIN:
      return
    if raw.get('slot1') != lead_one[0]:
      return   # the radar's slot 1 is not radard's lead: say nothing
    for vehicle in vehicles:
      if vehicle.get('colorRole') == 1 and _matches(vehicle, *lead_one):
        vehicle['colorRole'] = 0

  def _lead_ahead_braking(self, vehicles: list, radar_state: Any, lead_one: tuple | None, now: float) -> None:
    if lead_one is not None:
      for lead in sorted(getattr(radar_state, 'leadsCenter', ()) or (), key=lambda lead: finite_float(getattr(lead, 'dRel', 0.0))):
        values = _lead_values(lead)
        if (values is None or not bool(getattr(lead, 'radar', False)) or values[1] < lead_one[1] + AHEAD_MIN_M
            or abs(finite_float(getattr(lead, 'dPath', None), math.inf)) >= LANE_HALF_WIDTH_M):
          continue
        if finite_float(getattr(lead, 'aLeadK', None), 0.0) <= BRAKE_MPS2:
          self.braking[values[0]] = now
        break   # only the nearest car beyond the lead
    self.braking = {ident: seen for ident, seen in self.braking.items() if 0 <= now - seen <= BRAKE_HOLD_S}
    if not self.braking:
      return
    by_id = {}
    for lead in getattr(radar_state, 'leadsCenter', ()) or ():
      values = _lead_values(lead)
      if values is not None and values[0] in self.braking:
        by_id[values[0]] = values
    for values in by_id.values():
      for vehicle in vehicles:
        if vehicle.get('colorRole') != 1 and _matches(vehicle, *values):
          vehicle['brakeLight'] = True
          break

  def _stopped_far(self, payload: dict, vehicles: list, raw: dict | None, model: Any, now: float, v_ego: float,
                   radar_alignment: Any) -> None:
    seen = set()
    if raw is not None and math.isfinite(v_ego) and v_ego >= STOPPED_MIN_EGO_MPS and model is not None:
      for track in raw.get('tracks', ()):
        distance = track['distance']
        if track['dyn'] != STOPPED_DYN or not STOPPED_MIN_M <= distance <= STOPPED_MAX_M:
          continue
        lateral = track['lateral'] if radar_alignment is None else radar_alignment.right(distance, track['lateral'])
        path = drawing_path_y_at(model, camera_x(distance))
        previous = self.stopped.get(track['id'])
        width = STOPPED_KEEP_WIDTH_M if previous is not None and previous['confirmed'] else STOPPED_HALF_WIDTH_M
        if path is None or abs(lateral - path) > width:
          continue
        first = previous['first'] if previous is not None else now
        self.stopped[track['id']] = {'first': first, 'last': now, 'confirmed': now - first >= STOPPED_CONFIRM_S,
                                     'distance': distance, 'offset': lateral - path, 'rangeRate': track['rangeRate']}
        seen.add(track['id'])
    # A sighting goes on across short radar gaps; one that has been confirmed is drawn STOPPED_HOLD_S past its last
    # sighting, closing in at our speed (it stands).
    self.stopped = {ident: value for ident, value in self.stopped.items() if now - value['last'] <= STOPPED_GAP_S
                    or (value['confirmed'] and now - value['last'] <= STOPPED_HOLD_S)}
    shown = [value for value in self.stopped.values() if value['confirmed']]
    if not shown:
      return
    speed = v_ego if math.isfinite(v_ego) else 0.0
    value = min(shown, key=lambda value: value['distance'] - max(0.0, now - value['last']) * speed)
    distance = value['distance'] - max(0.0, now - value['last']) * speed
    if distance < STOPPED_MIN_M - 5.0:
      return   # close enough for the camera and radard: their lead takes over
    for vehicle in vehicles:   # already drawn (the camera saw it): light that one's lamps instead of adding another
      if (abs(finite_float(vehicle.get('distanceM'), math.inf) - distance) <= max(3.0, distance * GEOMETRY_GATE_FRACTION)
          and abs(finite_float(vehicle.get('lateralM'), math.inf) - (drawing_path_y_at(model, camera_x(distance)) or 0.0)
                  - value['offset']) <= 1.5):
        vehicle['brakeLight'] = True
        return
    draw_at = min(distance, STOPPED_DRAW_M)   # beyond the drawn road: at its end
    draw_path = drawing_path_y_at(model, camera_x(draw_at))
    if draw_path is None:
      return
    lateral = draw_path + value['offset']   # same offset from our path
    view = navdy_vehicle_view(model, draw_at, lateral)
    lane = vehicle_lane(model, draw_at, lateral)
    if view is None or not lane:
      return
    ident = next(ident for ident, item in self.stopped.items() if item is value)
    vehicles.append({
      'trackId': STOPPED_TRACK_ID_BASE + int(ident), 'screenX': view['screenX'], 'screenY': view['screenY'],
      'pxPerM': view['pxPerM'], 'yawDeg': vehicle_yaw(model, lane, draw_at, lateral),
      'distanceM': rounded(distance), 'relativeSpeedMps': rounded(value['rangeRate']),
      'lateralM': rounded(lateral, 2), 'lane': lane, 'source': 'radar', 'longitudinalLead': False, 'confidence': 0.5,
      'kind': 'car', 'brakeLight': True, 'colorRole': 0, 'stoppedFar': True,
    })
    payload['navVehicles'] = sorted(vehicles, key=lambda vehicle: vehicle['distanceM'], reverse=True)
