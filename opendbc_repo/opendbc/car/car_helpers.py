import os
import time
from urllib.parse import urlsplit

from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.structs import CarParams, CarParamsT
from opendbc.car.fingerprints import eliminate_incompatible_cars, all_legacy_fingerprint_cars
from opendbc.car.fw_versions import ObdCallback, get_fw_versions_ordered, get_present_ecus, match_fw_to_car
from opendbc.car.mock.values import CAR as MOCK
from opendbc.car.selected_car import get_selected_car_platform
from opendbc.car.values import BRANDS
from opendbc.car.vin import get_vin, is_valid_vin, VIN_UNKNOWN

from openpilot.common.params import Params


FRAME_FINGERPRINT = 100  # 1s
# Extra CAN read after the fingerprint for messages an interface still waits for (late_fingerprint_messages), e.g. a
# radar that starts after the camera. Counted in CAN packets like FRAME_FINGERPRINT (pandad sends 100 a second), so a
# log replay reads the same messages as the car did; the host-time and read-count bounds only stop a stalled CAN.
LATE_FINGERPRINT_FRAMES = 500  # 5s
# Every requested message must show up within this many packets of each other (one radar cycle is about 7), so pieces
# of a radar that comes and goes seconds apart never add up to a working one.
LATE_FINGERPRINT_WINDOW_FRAMES = 15
# A pause this long between CAN packets (pandad normally sends one every 10 ms, CAN or not) starts the window over, so
# a stall cannot squeeze pieces seconds apart into a few packets.
LATE_FINGERPRINT_MAX_GAP_S = 0.2
LATE_FINGERPRINT_TIMEOUT_S = 10.0
LATE_FINGERPRINT_MAX_RECVS = 1000


def format_git_source(remote: str | None, branch: str | None) -> str:
  remote = remote or ""
  # Normalize SCP-style SSH remotes as well as HTTPS/SSH URLs; never log credentials.
  if "://" not in remote:
    remote = "ssh://" + remote.replace(":", "/", 1)
  try:
    parsed = urlsplit(remote)
    parts = parsed.path.strip("/").split("/")
    owner = parts[0] if parsed.hostname and len(parts) >= 2 else "unknown"
  except ValueError:
    owner = "unknown"
  return f"{owner}/{branch or 'unknown'}"


def load_interfaces(brand_names):
  ret = {}
  for brand_name in brand_names:
    path = f'opendbc.car.{brand_name}'
    CarInterface = __import__(path + '.interface', fromlist=['CarInterface']).CarInterface
    for model_name in brand_names[brand_name]:
      ret[model_name] = CarInterface
  return ret


def _get_interface_names() -> dict[str, list[str]]:
  # returns a dict of brand name and its respective models
  brand_names = {}
  for brand in BRANDS:
    brand_name = brand.__module__.split('.')[-2]
    brand_names[brand_name] = [model.value for model in brand]

  return brand_names


# imports from directory opendbc/car/<name>/
interface_names = _get_interface_names()
interfaces = load_interfaces(interface_names)


def can_fingerprint(can_recv: CanRecvCallable) -> tuple[str | None, dict[int, dict]]:
  finger = gen_empty_fingerprint()
  candidate_cars = {i: all_legacy_fingerprint_cars() for i in [0, 1]}  # attempt fingerprint on both bus 0 and 1
  frame = 0
  car_fingerprint = None
  done = False

  while not done:
    # can_recv(wait_for_one=True) may return zero or multiple packets, so we increment frame for each one we receive
    can_packets = can_recv(wait_for_one=True)
    for can_packet in can_packets:
      for can in can_packet:
        # The fingerprint dict is generated for all buses, this way the car interface
        # can use it to detect a (valid) multipanda setup and initialize accordingly
        if can.src < 128:
          if can.src not in finger:
            finger[can.src] = {}
          finger[can.src][can.address] = len(can.dat)

        for b in candidate_cars:
          # Ignore extended messages and VIN query response.
          if can.src == b and can.address < 0x800 and can.address not in (0x7df, 0x7e0, 0x7e8):
            candidate_cars[b] = eliminate_incompatible_cars(can, candidate_cars[b])

      # if we only have one car choice and the time since we got our first
      # message has elapsed, exit
      for b in candidate_cars:
        if len(candidate_cars[b]) == 1 and frame > FRAME_FINGERPRINT:
          # fingerprint done
          car_fingerprint = candidate_cars[b][0]

      # bail if no cars left or we've been waiting for more than 2s
      failed = (all(len(cc) == 0 for cc in candidate_cars.values()) and frame > FRAME_FINGERPRINT) or frame > 200
      succeeded = car_fingerprint is not None
      done = failed or succeeded

      frame += 1

  return car_fingerprint, finger


def wait_for_late_fingerprint(can_recv: CanRecvCallable, CarInterface, candidate: str, fingerprints: dict[int, dict[int, int]],
                              frames: int = LATE_FINGERPRINT_FRAMES, window: int = LATE_FINGERPRINT_WINDOW_FRAMES,
                              max_gap: float = LATE_FINGERPRINT_MAX_GAP_S, timeout: float = LATE_FINGERPRINT_TIMEOUT_S,
                              max_recvs: int = LATE_FINGERPRINT_MAX_RECVS, monotonic=time.monotonic) -> dict[int, set[int]]:
  """Keep reading CAN for the messages the interface asks for, for up to `frames` packets. They count only when all of
  them arrive within `window` packets of each other, with no pause over `max_gap` seconds in between, and the interface
  then has nothing missing; only then are they written into fingerprints (nothing else is added). Otherwise fingerprints
  stay as they were. Returns what is missing."""
  late = getattr(CarInterface, "late_fingerprint_messages", None)
  wanted = {bus: set(addrs) for bus, addrs in (late(candidate, fingerprints) if late is not None else {}).items() if addrs}
  if not wanted:
    return {}

  start = last_packet = monotonic()
  last_seen: dict[tuple[int, int], tuple[int, int]] = {}  # (bus, address) -> (packet, length)
  found = False
  frame = recvs = 0
  while not found and frame < frames and recvs < max_recvs and monotonic() - start < timeout:
    can_packets = can_recv(wait_for_one=True)
    now = monotonic()
    if can_packets and now - last_packet > max_gap:
      last_seen.clear()
    for can_packet in can_packets:
      if frame >= frames:  # one read can return more packets than the budget has left
        break
      last_packet = now
      frame += 1
      for can in can_packet:
        if can.address in wanted.get(can.src, ()):
          last_seen[(can.src, can.address)] = (frame, len(can.dat))
      if len(last_seen) == sum(len(addrs) for addrs in wanted.values()) and \
         frame - min(seen_frame for seen_frame, _ in last_seen.values()) < window:
        trial = {bus: dict(msgs) for bus, msgs in fingerprints.items()}
        for (bus, address), (_, length) in last_seen.items():
          trial.setdefault(bus, {})[address] = length
        if not any(late(candidate, trial).values()):
          found = True
          break
    recvs += 1

  if found:
    for (bus, address), (_, length) in last_seen.items():
      fingerprints.setdefault(bus, {})[address] = length
  missing = {bus: addrs for bus, addrs in late(candidate, fingerprints).items() if addrs}
  carlog.warning({"event": "late fingerprint", "candidate": str(candidate), "packets": frame,
                  "waited": round(monotonic() - start, 2), "found": found,
                  "waited_for": {bus: sorted(addrs) for bus, addrs in wanted.items()},
                  "missing": {bus: sorted(addrs) for bus, addrs in missing.items()}})
  return missing


# **** for use live only ****
def fingerprint(can_recv: CanRecvCallable, can_send: CanSendCallable, set_obd_multiplexing: ObdCallback, num_pandas: int,
                cached_params: CarParamsT | None, skip_fw_query: bool = False) -> tuple[str | None, dict, str, list[CarParams.CarFw],
                                                                                      CarParams.FingerprintSource, bool]:
  fixed_fingerprint = os.environ.get('FINGERPRINT', "")
  skip_fw_query = skip_fw_query or bool(fixed_fingerprint) or bool(os.environ.get('SKIP_FW_QUERY', False))
  disable_fw_cache = os.environ.get('DISABLE_FW_CACHE', False)
  ecu_rx_addrs = set()

  start_time = time.monotonic()
  if not skip_fw_query:
    if cached_params is not None and cached_params.brand != "mock" and len(cached_params.carFw) > 0 and \
       cached_params.carVin is not VIN_UNKNOWN and not disable_fw_cache:
      carlog.warning("Using cached CarParams")
      vin_rx_addr, vin_rx_bus, vin = -1, -1, cached_params.carVin
      car_fw = list(cached_params.carFw)
      cached = True
    else:
      carlog.warning("Getting VIN & FW versions")
      # enable OBD multiplexing for VIN query
      # NOTE: this takes ~0.1s and is relied on to allow sendcan subscriber to connect in time
      set_obd_multiplexing(True)
      # VIN query only reliably works through OBDII
      vin_rx_addr, vin_rx_bus, vin = get_vin(can_recv, can_send, (0, 1))
      ecu_rx_addrs = get_present_ecus(can_recv, can_send, set_obd_multiplexing, num_pandas=num_pandas)
      car_fw = get_fw_versions_ordered(can_recv, can_send, set_obd_multiplexing, vin, ecu_rx_addrs, num_pandas=num_pandas)
      cached = False

    exact_fw_match, fw_candidates = match_fw_to_car(car_fw, vin)
  else:
    carlog.warning("Skipping VIN & FW query")
    vin_rx_addr, vin_rx_bus, vin = -1, -1, VIN_UNKNOWN
    exact_fw_match, fw_candidates, car_fw = True, set(), []
    cached = False

  if not is_valid_vin(vin):
    carlog.error({"event": "Malformed VIN", "vin": vin})
    vin = VIN_UNKNOWN
  carlog.warning("VIN %s", vin)

  # disable OBD multiplexing for CAN fingerprinting and potential ECU knockouts
  set_obd_multiplexing(False)

  fw_query_time = time.monotonic() - start_time

  # CAN fingerprint
  # drain CAN socket so we get the latest messages
  can_recv()
  car_fingerprint, finger = can_fingerprint(can_recv)

  exact_match = True
  source = CarParams.FingerprintSource.can

  # If FW query returns exactly 1 candidate, use it
  if len(fw_candidates) == 1:
    car_fingerprint = list(fw_candidates)[0]
    source = CarParams.FingerprintSource.fw
    exact_match = exact_fw_match

  if fixed_fingerprint:
    car_fingerprint = fixed_fingerprint
    source = CarParams.FingerprintSource.fixed

  carlog.error({"event": "fingerprinted", "car_fingerprint": str(car_fingerprint), "source": source, "fuzzy": not exact_match,
                "cached": cached, "fw_count": len(car_fw), "ecu_responses": list(ecu_rx_addrs), "vin_rx_addr": vin_rx_addr,
                "vin_rx_bus": vin_rx_bus, "fingerprints": repr(finger), "fw_query_time": fw_query_time})

  return car_fingerprint, finger, vin, car_fw, source, exact_match


def get_car(can_recv: CanRecvCallable, can_send: CanSendCallable, set_obd_multiplexing: ObdCallback, alpha_long_allowed: bool,
            is_release: bool, num_pandas: int = 1, cached_params: CarParamsT | None = None):
  selected_car = Params().get("CarSelected3")
  forced_candidate = get_selected_car_platform(selected_car) if selected_car else None

  # A valid manual selection doesn't need active VIN, ECU presence, or firmware queries.
  # Keep passive CAN fingerprinting since interfaces use it to detect buses and optional equipment.
  candidate, fingerprints, vin, car_fw, source, exact_match = fingerprint(can_recv, can_send, set_obd_multiplexing, num_pandas,
                                                                          cached_params, skip_fw_query=forced_candidate is not None)

  if forced_candidate is not None:
    candidate = forced_candidate
    source = CarParams.FingerprintSource.fixed
    exact_match = True

  if candidate is None:
    carlog.error({"event": "car doesn't match any fingerprints", "fingerprints": repr(fingerprints)})
    candidate = "MOCK"

  CarInterface = interfaces[candidate]
  wait_for_late_fingerprint(can_recv, CarInterface, candidate, fingerprints)

  print(f"SelectedCar = {candidate}")
  Params().put("CarName", str(candidate))

  Params().put("FingerPrints", str(fingerprints))
  CP: CarParams = CarInterface.get_params(candidate, fingerprints, car_fw, alpha_long_allowed, is_release, docs=False)
  CP.carVin = vin
  CP.carFw = car_fw
  CP.fingerprintSource = source
  CP.fuzzyFingerprint = not exact_match

  params = Params()
  print("Carrot GitBranch = {}, {}".format(format_git_source(params.get("GitRemote"), params.get("GitBranch")),
                                         params.get("GitCommitDate")))

  return interfaces[CP.carFingerprint](CP)


def get_demo_car_params():
  platform = MOCK.MOCK
  CarInterface = interfaces[platform]
  CP = CarInterface.get_non_essential_params(platform)
  return CP
