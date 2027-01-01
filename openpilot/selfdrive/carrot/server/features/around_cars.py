"""The cars around us for the app's HLV road view, as the external monitor has them (display only).

Only for cars that report none themselves (the Trailblazer): vehicle_class_shadow.py finds them in the comma's own
cameras' pictures about once a second and cluster_camera_cars.py follows each in between. viz_can.py sends the message
as "aroundCars" on /ws/viz?navi=1&cars=1, 5 times a second, and the page draws them like those a Jetson sees
(web/src/features/drive/contents/traverse_hlv_comma/adapter.js).

  {"cars": [{"id", "kind", "x", "y", "speed", "across", "faces"}], "lead": {"x", "y"} | null}

x metres ahead of the camera, y to the right, speed over the ground along our way and across it (m/s), faces 1 our way,
-1 toward us, 0 a person. "lead": where the car ahead really is, when the driving model alone told of it, while we
hardly move, and the picture shows it elsewhere.
"""
from __future__ import annotations

import json
import math
import time
from typing import Any

from openpilot.selfdrive.carrot.cluster.cluster_camera_cars import CAMERA_TO_RADAR_M, CameraCars
from openpilot.selfdrive.carrot.cluster.cluster_models import DetectedVehicle
from openpilot.selfdrive.carrot.cluster.cluster_vehicle_class import VEHICLE_CLASS_PATH, VehicleClassReader

STALE_S = 1.0


class AroundCars:
  def __init__(self, path: str = VEHICLE_CLASS_PATH, mono_ns=time.monotonic_ns) -> None:
    self.reader, self.cars, self.mono_ns = VehicleClassReader(path), CameraCars(), mono_ns
    self.v_ego, self.v_at = 0.0, -math.inf
    self.lead: DetectedVehicle | None = None
    self.lead_at = -math.inf

  def hear(self, service: str, payload: bytes, log_module: Any) -> None:
    """A carState or radarState as it goes to the page."""
    now = self.mono_ns() / 1e9
    with log_module.Event.from_bytes(payload) as event:
      if service == 'carState':
        self.v_ego, self.v_at = float(event.carState.vEgo), now
      elif service == 'radarState':
        lead = event.radarState.leadOne
        self.lead_at = now
        self.lead = DetectedVehicle('L1', float(lead.dRel), -float(lead.yRel), source='radarState',
                                    radar_track_id=0 if lead.radar else None) if lead.status else None

  def message(self) -> bytes | None:
    """None while there is nothing to go by: the car is off, or nobody looks for cars in the pictures."""
    now_ns = self.mono_ns()
    now = now_ns / 1e9
    self.reader.read()
    if self.reader.record is None or now - self.v_at > STALE_S:
      self.cars.clear()
      return None
    lead = self.lead if now - self.lead_at <= STALE_S else None
    objects, vehicles = self.cars.around(self.reader.record, now_ns, max(0.0, self.v_ego), (lead,) if lead else ())
    cars = []
    for one in objects:
      away, across = self.cars.speed(one.object_id)
      person = one.kind == 'ped'
      cars.append({'id': one.object_id, 'kind': one.kind, 'x': round(one.forward_m + CAMERA_TO_RADAR_M, 2), 'y': round(one.lateral_m, 2),
                   'speed': round(self.v_ego + away, 2), 'across': round(across, 2), 'faces': 0 if person else -1 if one.oncoming else 1})
    moved = vehicles[0] if lead and vehicles and vehicles[0] is not lead else None
    return json.dumps({'cars': cars, 'lead': {'x': round(moved.longitudinal_m + CAMERA_TO_RADAR_M, 2), 'y': round(moved.lateral_m, 2)}
                       if moved else None}, separators=(',', ':')).encode()
