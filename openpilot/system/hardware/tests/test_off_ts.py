"""off_ts (the automatic-shutdown offroad clock) runs from ignition-off, not
from should_start going false, so a long startup block with the ignition on
cannot make the device power off the moment the ignition is turned off.

Extracted by AST, as in the manager tests, to avoid hardwared's device imports."""
import ast
from pathlib import Path

import pytest


@pytest.fixture(scope="module")
def update_off_ts():
  path = Path(__file__).parents[1] / 'hardwared.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definition = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'update_off_ts')
  namespace = {}
  exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace['update_off_ts']


def test_ignition_on_never_ages_off_ts(update_off_ts):
  # Startup blocked for hours with the ignition on: no offroad clock running.
  off_ts = None
  for now in (0., 60., 3600., 7200.):
    off_ts = update_off_ts(off_ts, ignition=True, started=False, now=now)
    assert off_ts is None
  # Ignition off: the clock starts now, giving the full MaxTimeOffroadMin.
  assert update_off_ts(off_ts, ignition=False, started=False, now=7200.) == 7200.


def test_started_resets_and_offroad_stretch_is_kept(update_off_ts):
  assert update_off_ts(100., ignition=False, started=True, now=200.) is None
  assert update_off_ts(100., ignition=True, started=True, now=200.) is None
  assert update_off_ts(100., ignition=False, started=False, now=200.) == 100.
  assert update_off_ts(None, ignition=False, started=False, now=200.) == 200.
