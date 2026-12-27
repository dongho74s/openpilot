import os
import subprocess

import pytest

from openpilot.system.hardware.tici import hardware


@pytest.fixture
def comma(tmp_path, monkeypatch):
  class Comma(hardware.Tici):
    model, lite, millivolts = "tizi", False, 13900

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

    @property
    def suspended(self):
      return self.suspend.read_text().strip() == "1"

  c = Comma()
  monkeypatch.setattr(hardware, "USB_TYPEC_MODE_PATH", c.mode)
  monkeypatch.setattr(hardware, "USB_INPUT_SUSPEND_PATH", c.suspend)
  monkeypatch.setattr(hardware, "is_c3x_lite", lambda: c.lite)
  monkeypatch.setattr(hardware.time, "sleep", lambda s: None)
  return c


def test_refuses_once(comma):
  assert [comma.refuse_usb_power() for _ in range(3)] == [True, False, False]
  assert comma.suspended


@pytest.mark.parametrize("change", [
  {"model": "mici"}, {"model": "tici"}, {"lite": True},
  {"millivolts": 0}, {"millivolts": 5000}, {"millivolts": 10999}, {"millivolts": None},   # USB may be all it has
])
def test_leaves_other_commas_and_a_comma_without_the_cars_power_alone(comma, change):
  for name, value in change.items():
    setattr(comma, name, value)
  assert not comma.refuse_usb_power() and not comma.suspended


@pytest.mark.parametrize("mode", ["Nothing attached", "Sink attached", "Powered cable w/ sink", "Audio Adapter", ""])
def test_leaves_a_port_that_gives_no_power_alone(comma, mode):
  comma.mode.write_text(mode)
  assert not comma.refuse_usb_power() and not comma.suspended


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
  assert not comma.refuse_usb_power()


@pytest.mark.parametrize("change", [{"millivolts": 0}, {"mode": "Sink attached"}, {"mode": "Nothing attached"}])
def test_a_change_while_the_command_for_the_permission_runs(comma, monkeypatch, change):
  def chmod(cmd, **kwargs):
    assert cmd[:2] == ["sudo", "-n"] and kwargs["timeout"] <= 5
    comma.millivolts = change.get("millivolts", comma.millivolts)
    comma.mode.write_text(change.get("mode", comma.mode.read_text()))
  monkeypatch.setattr(os, "access", lambda path, mode: False)
  monkeypatch.setattr(subprocess, "run", chmod)
  assert not comma.refuse_usb_power() and not comma.suspended


def test_the_cars_power_has_to_stay(comma, monkeypatch):
  readings = iter([13900, 13900, 6000])
  monkeypatch.setattr(comma, "get_voltage", lambda: next(readings))
  assert not comma.refuse_usb_power() and not comma.suspended


def test_a_command_that_hangs(comma, monkeypatch):
  def hangs(cmd, **kwargs):
    raise subprocess.TimeoutExpired(cmd, kwargs["timeout"])
  monkeypatch.setattr(os, "access", lambda path, mode: False)
  monkeypatch.setattr(subprocess, "run", hangs)
  assert not comma.refuse_usb_power() and not comma.suspended
