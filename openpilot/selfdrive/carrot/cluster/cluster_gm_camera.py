"""GM front-camera object tracks (F_Vision_Obj_Track, bus 1) for HUD layout 2: what each object near us is.

The radar tracks the HUD draws (liveTracks) carry no class, so a person or a motorcycle was drawn as a car. The GM
front camera classifies its objects (car, truck, motorcycle, pedestrian) in CAN frames no cereal service carries; the
carrot web's 3D and pretty views read the same frames (web/src/features/drive/contents/traverse_live/state.js
visionObjects, view.js vehicleModel), and this module decodes them the same way.

The in-car HUD does not subscribe to `can` (pycapnp over ~5,000 frames/s is too much for it). GmCameraCanReader
drains the raw `can` socket every 100 ms and picks the twelve object frames and BCM lamp state from the capnp bytes
(cluster_raw_can.py, the carrot web live view's method: about 1 % of one comma core), only while the car is a GM.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from cluster_models import CameraObject
from cluster_raw_can import RawCanPicker

GM_CAMERA_BUS = 1
GM_CAMERA_OBJECT_ADDRS = frozenset((*range(0x421, 0x427), *range(0x441, 0x447)))
CAMERA_TO_RADAR_M = 1.52      # the camera sits this far behind the radar (pretty_view.js RADAR_TO_CAMERA_M)
OBJECT_STALE_S = 0.25         # objects come at 25 Hz; a slot not refreshed for this long is empty
READ_INTERVAL_S = 0.1


def object_kind(obj_type: int, width_m: float) -> str:
  """As the 3D view draws it: type 3 motorcycle, 4 pedestrian, 2 truck when wider than 2.1 m (a narrower one is a
  pickup, drawn as a car); anything else a car."""
  if obj_type == 3:
    return "moto"
  if obj_type == 4:
    return "ped"
  if obj_type == 2 and width_m > 2.1:
    return "truck"
  return "car"


def _signed(value: int, bits: int) -> int:
  return value - (1 << bits) if value & (1 << (bits - 1)) else value


def decode_gm_camera_object(address: int, data: bytes) -> CameraObject | None:
  """One F_Vision_Obj_Track frame -> the object in the HUD's frame (forward from the radar like radarState dRel,
  lateral right-positive like RadarPoint), or None for an empty slot."""
  if address not in GM_CAMERA_OBJECT_ADDRS or len(data) != 8:
    return None
  d = data
  object_id = d[0] >> 2
  if object_id == 0:
    return None
  obj_type = (d[1] >> 3) & 0xF
  azimuth = math.radians(_signed(((d[1] & 7) << 7) | (d[2] >> 1), 10) * 0.1)
  range_m = (((d[2] & 1) << 11) | (d[3] << 3) | (d[4] >> 5)) * 0.1
  if range_m < 1.0:
    return None
  width_m = (d[7] & 0x3F) * 0.25
  kind = object_kind(obj_type if obj_type in (1, 2, 3, 4) else 1, width_m)
  return CameraObject(
    object_id=object_id,
    forward_m=range_m * math.cos(azimuth) - CAMERA_TO_RADAR_M,
    lateral_m=-range_m * math.sin(azimuth),     # azimuth is left-positive
    width_m=width_m,
    kind=kind,
    oncoming=(d[1] >> 7) == 0,
  )


class GmCameraObjects:
  """The latest object in each of the camera's twelve slots, with the time it came."""

  def __init__(self) -> None:
    self.slots: dict[int, tuple[float, CameraObject | None]] = {}
    self.bcm: tuple[float, bytes] = (-1.0, b"")
    self.trail: list[tuple[int, float, CameraObject | None]] | None = None      # all that came, for whoever takes it (cluster_live, mode 5)

  def feed(self, address: int, data: bytes, t: float) -> None:
    if address == 0x140 and t >= self.bcm[0]:
      self.bcm = (t, data)
    elif address in GM_CAMERA_OBJECT_ADDRS:
      self.slots[address] = (t, decode_gm_camera_object(address, data))
      if self.trail is not None:
        self.trail.append((address, *self.slots[address]))

  def at(self, t: float) -> tuple[CameraObject, ...]:
    return tuple(obj for seen, obj in self.slots.values() if obj is not None and -0.05 <= t - seen <= OBJECT_STALE_S)


@dataclass
class GmCameraCanReader:
  """Drains the raw `can` socket every READ_INTERVAL_S and feeds the camera's object frames to `objects`, each at
  its own logMonoTime (the clock the parser's event times use)."""
  messaging: Any
  log_module: Any
  objects: GmCameraObjects
  # Pick the display lamp frame in the same batch, without opening another CAN socket.
  picker: RawCanPicker = field(default_factory=lambda: RawCanPicker({GM_CAMERA_BUS: GM_CAMERA_OBJECT_ADDRS, 0: {0x140}}))
  sock: Any = None
  next_read_t: float = 0.0
  failed: bool = False

  def poll(self, clock: Callable[[], float] = time.monotonic) -> bool:
    """True when it read the socket (at most every READ_INTERVAL_S)."""
    now = clock()
    if self.failed or now < self.next_read_t:
      return False
    self.next_read_t = now + READ_INTERVAL_S
    try:
      if self.sock is None:
        self.sock = self.messaging.sub_sock("can", conflate=False)
      raws = self.messaging.drain_sock_raw(self.sock)
      frames = self.picker.pick(raws, self.log_module) if raws else []
    except Exception as exc:
      print(f"GM camera objects: CAN read failed, stopping: {exc}", flush=True)
      self.failed = True
      return False
    for _bus, address, log_mono, data in frames:
      self.objects.feed(address, data, log_mono / 1_000_000_000.0)
    return True
