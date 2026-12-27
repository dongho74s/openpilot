import pytest

from openpilot.system.hardware.tici import hardware


@pytest.fixture
def comma(tmp_path, monkeypatch):
  class Comma(hardware.Tici):
    model, lite, millivolts, writes = "tizi", False, 13900, 0

    def __init__(self):
      self.mode, self.suspend = tmp_path / "typec_mode", tmp_path / "input_suspend"
      self.mode.write_text("Source attached (default current)\n")
      self.suspend.write_text("0\n")

    def get_device_type(self):
      return self.model

    def get_voltage(self):
      if self.millivolts is None:
        raise FileNotFoundError
      return self.millivolts

  c = Comma()

  def write(value, path):
    c.writes += 1
    path.write_text(value + "\n")
  monkeypatch.setattr(hardware, "USB_TYPEC_MODE_PATH", c.mode)
  monkeypatch.setattr(hardware, "USB_INPUT_SUSPEND_PATH", c.suspend)
  monkeypatch.setattr(hardware, "is_c3x_lite", lambda: c.lite)
  monkeypatch.setattr(hardware, "sudo_write", write)
  return c


def test_refuses_once(comma):
  assert [comma.refuse_usb_power() for _ in range(3)] == [True, False, False]
  assert comma.suspend.read_text() == "1\n" and comma.writes == 1


@pytest.mark.parametrize("change", [
  {"model": "mici"}, {"model": "tici"}, {"lite": True},
  {"millivolts": 0}, {"millivolts": 5000}, {"millivolts": 10999}, {"millivolts": None},   # USB may be all it has
])
def test_leaves_other_commas_and_a_comma_without_the_cars_power_alone(comma, change):
  for name, value in change.items():
    setattr(comma, name, value)
  assert not comma.refuse_usb_power() and comma.writes == 0


@pytest.mark.parametrize("mode", ["Nothing attached", "Sink attached", "Powered cable w/ sink", "Audio Adapter", ""])
def test_leaves_a_port_that_gives_no_power_alone(comma, mode):
  comma.mode.write_text(mode)
  assert not comma.refuse_usb_power() and comma.writes == 0


def test_power_that_comes_later(comma):
  comma.mode.write_text("Nothing attached\n")
  comma.millivolts = 0
  assert not comma.refuse_usb_power()
  comma.mode.write_text("Source attached (default current)\n")
  assert not comma.refuse_usb_power()
  comma.millivolts = 12100
  assert comma.refuse_usb_power()


@pytest.mark.parametrize("missing", ["mode", "suspend"])
def test_missing_files(comma, missing):
  getattr(comma, missing).unlink()
  assert not comma.refuse_usb_power() and comma.writes == 0


def test_a_write_that_did_nothing(comma, monkeypatch):
  monkeypatch.setattr(hardware, "sudo_write", lambda value, path: None)
  assert not comma.refuse_usb_power()
