"""LaneChangeBsmAbort: modeld clears the stock model's desire history (desire_q) when desire_helper turns a lane change
back, and only offers the turn-back while that model drives (desire_history_clearable)."""
from types import SimpleNamespace

import numpy as np
from tinygrad.tensor import Tensor

from openpilot.selfdrive.modeld.modeld import ModelState, clear_model_desire_history, desire_history_clearable


def model_state(state_model=False, with_queue=True):
  m = ModelState.__new__(ModelState)
  m.state_model = state_model
  m.input_queues = {'feat_q': Tensor(np.ones((96, 1, 512), np.float32)).contiguous().realize()}
  if with_queue:
    m.input_queues['desire_q'] = Tensor(np.ones((100, 1, 8), np.float32)).contiguous().realize()
  return m


def test_clear_zeroes_only_the_desire_history():
  m = model_state()
  assert m.clear_desire_history()
  assert not m.input_queues['desire_q'].numpy().any()
  assert m.input_queues['feat_q'].numpy().all()


def test_a_model_keeping_the_history_in_its_graph_is_not_cleared():
  m = model_state(state_model=True)
  assert not m.clear_desire_history()
  assert m.input_queues['desire_q'].numpy().all()


def test_the_jetlink_wrapper_clears_its_internal_model():
  small = model_state()
  assert clear_model_desire_history(SimpleNamespace(small=small, active=False))
  assert not small.input_queues['desire_q'].numpy().any()


def test_clearable_only_while_the_stock_comma_model_drives():
  stock = model_state()
  assert desire_history_clearable(stock, None, False)
  assert desire_history_clearable(SimpleNamespace(small=stock, active=False), None, False)
  assert not desire_history_clearable(SimpleNamespace(small=stock, active=True), None, False)   # the Jetson drives
  assert not desire_history_clearable(stock, SimpleNamespace(), False)        # a user-selected internal model
  assert not desire_history_clearable(stock, None, True)                      # an eGPU model
  assert not desire_history_clearable(model_state(state_model=True), None, False)
  assert not desire_history_clearable(model_state(with_queue=False), None, False)
  assert not desire_history_clearable(SimpleNamespace(), None, False)
