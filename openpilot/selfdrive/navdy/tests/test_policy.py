from types import SimpleNamespace

import pytest

from openpilot.selfdrive.navdy.policy import AMBIENT_PARAM, PARAM, read_ambient_module, read_transport_mode, transport_policy


@pytest.mark.parametrize('mode,legacy,expected', [
  (0, False, 'usb_first'), (0, True, 'bluetooth_only'),
  (1, False, 'usb_only'), (1, True, 'usb_only'),
  (2, False, 'bluetooth_only'), (2, True, 'bluetooth_only'),
  (3, False, 'phone_direct'), (3, True, 'phone_direct'),
])
def test_explicit_mode_overrides_only_transport_not_peer(mode, legacy, expected):
  assert transport_policy(mode, legacy) == expected


@pytest.mark.parametrize('mode', [None, True, False, '1', 1.0, -1, 4])
def test_invalid_mode_never_silently_enables_a_transport(mode):
  with pytest.raises(ValueError):
    transport_policy(mode, True)


@pytest.mark.parametrize('raw,expected', [(None, 0), (b'0', 0), (b'1', 1), (b'2', 2), (b'3', 3), (b'1\n', 1), (b'\t2 ', 2)])
def test_reads_current_param_directory_without_native_key_rebuild(tmp_path, raw, expected):
  def path(key):
    assert key == PARAM
    return str(tmp_path / key)
  params = SimpleNamespace(get_param_path=path)
  if raw is not None:
    (tmp_path / PARAM).write_bytes(raw)
  assert read_transport_mode(params) == expected


@pytest.mark.parametrize('raw', [b'', b' ', b'1.0', b'true', b'4', b'-1', b'1' * 1000, b'1' + b' ' * 100])
def test_bad_persistent_value_is_rejected(tmp_path, raw):
  (tmp_path / PARAM).write_bytes(raw)
  with pytest.raises(ValueError):
    read_transport_mode(SimpleNamespace(get_param_path=lambda _: str(tmp_path / PARAM)))


@pytest.mark.parametrize('raw,expected', [(None, False), (b'0', False), (b'1', True), (b'1\n', True), (b'', False),
                                          (b'true', False), (b'2', False), (b'1' * 1000, False),
                                          (b'1' + b' ' * 63 + b'0', False), (b'1' + b' ' * 62 + b'0', False)])
def test_the_ambient_module_is_off_unless_set(tmp_path, raw, expected):
  def path(key):
    assert key == AMBIENT_PARAM
    return str(tmp_path / key)
  if raw is not None:
    (tmp_path / AMBIENT_PARAM).write_bytes(raw)
  assert read_ambient_module(SimpleNamespace(get_param_path=path)) is expected


def test_an_unreadable_ambient_setting_is_off_and_never_raises():
  def broken(_key):
    raise RuntimeError('no native params')
  assert read_ambient_module(SimpleNamespace(get_param_path=broken)) is False
