"""Persistent transport choice, independent of the paired Bluetooth identity."""
import os
import tempfile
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


def _read_value(params, key):
  """The stripped file value, as strict as read_navigation_source: None if missing, b'?' if too long (a damaged file
  can start with a valid value). Raises if unreadable."""
  try:
    with Path(params.get_param_path(key)).open('rb') as stream:
      raw = stream.read(17)
  except FileNotFoundError:
    return None
  return raw.strip() if len(raw) <= 16 else b'?'


def _write_file(params, key, raw):
  """The native writer's atomic write (temp file outside the `d` link, fsync, rename, fsync the folder), for a running
  table that predates the key: its put_int refuses an unknown key."""
  path = Path(params.get_param_path(key))
  fd, temp = tempfile.mkstemp(prefix='.tmp_value_', dir=path.parent.parent)
  try:
    with os.fdopen(fd, 'wb') as stream:
      fd = -1
      stream.write(raw)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(temp, path)
    temp = None
    folder = os.open(path.parent, os.O_RDONLY)
    try:
      os.fsync(folder)
    finally:
      os.close(folder)
  finally:
    if fd >= 0:
      os.close(fd)
    if temp is not None:
      Path(temp).unlink(missing_ok=True)


def _put_int(params, key, value):
  """put_int, checked by reading the file back: the Python put_int drops the native writer's error (Codex review
  2026-12-11). A running table that refuses the key gets the native writer's file write instead. A value that is not
  there afterwards raises; it is never written again here, since Carrot Web may have saved the user's choice in
  between (the next 5 s check starts over from what is saved then)."""
  want = str(value).encode()
  try:
    params.put_int(key, value)
  except Exception:   # an old table refuses a key it does not know
    _write_file(params, key, want)
  if _read_value(params, key) != want:
    raise OSError(f'{key} did not keep {value}')


def migrate_legacy_phone_direct(params=None) -> bool:
  """Moves phone direct out of the Navdy connection mode (3) into the navigation input (2, Bluetooth), where the
  settings now offer it: Navdy input with mode 3 becomes Bluetooth input with mode 0. Network input keeps its
  source; mode 3 then only kept a phone link whose guidance that input ignores. The source is written and read back
  first, so a stop or a failed write in between still reads as phone direct, and a source that cannot be read leaves
  mode 3 as it is (raises; it still reads as phone direct). True when it changed anything."""
  params = _params(params)
  if read_transport_mode(params) != LEGACY_PHONE_DIRECT_MODE:
    return False
  raw = _read_value(params, SOURCE_PARAM)
  if raw not in (None, b'0', b'1', b'2'):
    raise ValueError(f'{SOURCE_PARAM} unreadable; phone direct stays connection mode 3')
  if raw == b'1':
    _put_int(params, SOURCE_PARAM, SOURCE_BLUETOOTH)
  _put_int(params, PARAM, 0)
  return True


# carrot_serv reads the navigation input once, when it starts, so network <-> the others needs a comma restart; the
# Navdy bridge switches its link live. These /dev/shm files (gone at every boot) let the bridge link what carrot_serv
# reads until that restart, whatever was saved or restored since and however it was saved (Codex review 2026-12-11).
STARTED_SOURCE_PATH = Path('/dev/shm/carrot_navigation_input')   # carrot_serv: the input it started with
NAVDY_INPUT_PATH = Path('/dev/shm/navdy_navigation_input')       # Navdy bridge: the last Navdy HUD/Bluetooth saved


def _read_shm(path):
  """0-2 from one of the files above; None if missing or anything else. Never raises."""
  try:
    with path.open('rb') as stream:
      raw = stream.read(17)
  except Exception:
    return None
  return int(raw.strip()) if len(raw) <= 16 and raw.strip() in (b'0', b'1', b'2') else None


def _write_shm(path, value):
  """Never raises: a missing file only means following the saved input, as before."""
  try:
    temp = path.with_name(f'.{path.name}.{os.getpid()}')
    temp.write_bytes(str(value).encode())
    os.replace(temp, path)
  except Exception:
    pass


def publish_started_source(source, path=None):
  _write_shm(path or STARTED_SOURCE_PATH, source if source in (0, 1, 2) else 0)


def remember_navdy_input(source, path=None):
  if source in (1, 2):
    _write_shm(path or NAVDY_INPUT_PATH, source)


def source_in_use(saved, started, last_navdy_input) -> int:
  """The input the Navdy bridge links for: the saved one, except that with network saved while carrot_serv still
  reads Navdy guidance (it started with Navdy HUD or Bluetooth), the last Navdy HUD/Bluetooth choice stays until
  the comma restarts. Navdy HUD <-> Bluetooth always follows the saved choice at once."""
  if saved != 0 or started not in (1, 2):
    return saved
  return last_navdy_input if last_navdy_input in (1, 2) else started


def read_source_in_use(params=None, *, started_path=None, navdy_input_path=None) -> int:
  """source_in_use from the saved input and the files above. Never raises."""
  return source_in_use(read_navigation_source(params), _read_shm(started_path or STARTED_SOURCE_PATH),
                       _read_shm(navdy_input_path or NAVDY_INPUT_PATH))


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
  # No HUD at all: the comma takes the HUD's place on the phone's Bluetooth link (phone_link.py, 2026-12-09).
  # Bluetooth navigation input since 2026-12-11, whatever the HUD's connection mode says (even a damaged one); the
  # old connection mode 3 still reads the same.
  if source == SOURCE_BLUETOOTH:
    return 'phone_direct'
  if type(mode) is not int or mode not in (0, 1, 2, 3):
    raise ValueError('Invalid Navdy connection mode')
  if mode == LEGACY_PHONE_DIRECT_MODE:
    return 'phone_direct'
  if mode == 1:
    return 'usb_only'
  if mode == 2 or legacy_bluetooth_only:
    return 'bluetooth_only'
  return 'usb_first'
