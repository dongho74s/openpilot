"""Persistent transport choice, independent of the paired Bluetooth identity."""
from pathlib import Path

PARAM = 'NavdyConnectionMode'
SOURCE_PARAM = 'CarrotNaviSource'      # 0 network, 1 Navdy HUD, 2 Bluetooth (the phone apps, no HUD: phone direct)
AMBIENT_PARAM = 'NavdyAmbientModule'   # phone direct: the car has an ambient light module for the comma to drive
SOURCE_BLUETOOTH = 2
LEGACY_PHONE_DIRECT_MODE = 3   # phone direct was a Navdy connection mode until 2026-12-11; read as before


def _params(params):
  if params is None:
    from openpilot.common.params import Params
    params = Params()
  return params


def read_transport_mode(params=None):
  params = _params(params)
  # A running native Params table can predate a source-only update. Use its
  # resolved directory, not a second configuration file or a hard-coded root.
  path = Path(params.get_param_path(PARAM))
  try:
    with path.open('rb') as stream:
      raw = stream.read(17)
  except FileNotFoundError:
    return 0
  if len(raw) > 16 or raw.strip() not in (b'0', b'1', b'2', b'3'):
    raise ValueError('NavdyConnectionMode must be 0, 1, 2 or 3')
  return int(raw.strip())


def read_navigation_source(params=None) -> int:
  """CarrotNaviSource from its file, as above. Missing, unreadable or anything but 0-2 is 0 (network): the source
  only says whether the link is the phone's, and a damaged file must not stop the Navdy link."""
  try:
    with Path(_params(params).get_param_path(SOURCE_PARAM)).open('rb') as stream:
      raw = stream.read(17)
  except Exception:   # the bridge loop calls this every 5 s: never let it raise
    return 0
  return int(raw.strip()) if len(raw) <= 16 and raw.strip() in (b'0', b'1', b'2') else 0


def migrate_legacy_phone_direct(params=None) -> bool:
  """Moves phone direct out of the Navdy connection mode (3) into the navigation input (2, Bluetooth), where the
  settings now offer it: Navdy input with mode 3 becomes Bluetooth input with mode 0. Network input keeps its
  source; mode 3 then only kept a phone link whose guidance that input ignores. The source is written first, so a
  stop in between still reads as phone direct. True when it changed anything."""
  params = _params(params)
  if read_transport_mode(params) != LEGACY_PHONE_DIRECT_MODE:
    return False
  if read_navigation_source(params) == 1:
    params.put_int(SOURCE_PARAM, SOURCE_BLUETOOTH)
  params.put_int(PARAM, 0)
  return True


def phone_direct_selected(mode, source) -> bool:
  return source == SOURCE_BLUETOOTH or mode == LEGACY_PHONE_DIRECT_MODE


def read_ambient_module(params=None) -> bool:
  """Whether phone direct mode drives an ambient light module (off unless set: most cars have none, and looking for
  one keeps a Bluetooth LE scan going). Unreadable or anything but 1 is off."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    # As above: the file, not the native table, which can predate the key.
    with Path(params.get_param_path(AMBIENT_PARAM)).open('rb') as stream:
      raw = stream.read(65)
  except Exception:   # the bridge loop calls this every 5 s: never let it raise
    return False
  return len(raw) <= 64 and raw.strip() == b'1'   # anything longer or else (a damaged file) is off


def transport_policy(mode, legacy_bluetooth_only, source=0):
  if type(mode) is not int or mode not in (0, 1, 2, 3):
    raise ValueError('Invalid Navdy connection mode')
  if phone_direct_selected(mode, source):
    # No HUD at all: the comma takes the HUD's place on the phone's Bluetooth link (phone_link.py, 2026-12-09).
    # Bluetooth navigation input since 2026-12-11; the old connection mode 3 still reads the same.
    return 'phone_direct'
  if mode == 1:
    return 'usb_only'
  if mode == 2 or legacy_bluetooth_only:
    return 'bluetooth_only'
  return 'usb_first'
