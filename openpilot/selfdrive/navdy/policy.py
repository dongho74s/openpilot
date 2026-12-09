"""Persistent transport choice, independent of the paired Bluetooth identity."""
from pathlib import Path

PARAM = 'NavdyConnectionMode'
AMBIENT_PARAM = 'NavdyAmbientModule'   # phone direct: the car has an ambient light module for the comma to drive


def read_transport_mode(params=None):
  if params is None:
    from openpilot.common.params import Params
    params = Params()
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


def transport_policy(mode, legacy_bluetooth_only):
  if type(mode) is not int or mode not in (0, 1, 2, 3):
    raise ValueError('Invalid Navdy connection mode')
  if mode == 3:
    # No HUD at all: the comma takes the HUD's place on the phone's Bluetooth link (phone_link.py, 2026-12-09).
    return 'phone_direct'
  if mode == 1:
    return 'usb_only'
  if mode == 2 or legacy_bluetooth_only:
    return 'bluetooth_only'
  return 'usb_first'
