"""What makes the button in Carrot Web do anything: a port once brought the page and the flasher without these two, so a request
was taken by nobody."""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]


def calls(path):
  return {ast.unparse(node.func): node for node in ast.walk(ast.parse((ROOT / path).read_text())) if isinstance(node, ast.Call)}


def test_pandad_waits_with_the_flasher():
  found = calls('openpilot/selfdrive/pandad/pandad.py')
  assert 'pedal_flash.wait' in found and 'process.wait' not in found
  assert len(found['pedal_flash.wait'].args) == 4


def test_a_request_takes_the_car_offroad():
  source = (ROOT / 'openpilot/system/hardware/hardwared.py').read_text()
  assert '"not_pedal_flash": True' in source
  assert 'onroad_conditions["not_pedal_flash"] = pedal_flash.request() is None' in source
