"""Display mode is the only external-HUD layout selector (unified 2026-12-16).

ClusterHudDisplayMode carries only 0, 4, 8, 10 (10 = layout 3), 11 and 12 (HLV) since
2026-12-17; retired values fall back to 0. Pre-unification values (display 0 off, 1 current, 2 3-panel,
3 3-panel+map, 4-6 empty shells, plus the retired ClusterHudScreenMode) are
migrated once at HUD startup, guarded by the ClusterHudDisplayUnified marker.
"""
import importlib
import json
import sys
import types
from pathlib import Path

import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
ROOT = CARROT_DIR.parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))

from cluster_config import (
  CLUSTER_HUD_PARAM,
  CLUSTER_LAYOUT_3PANEL_MAP,
  CLUSTER_LAYOUT_CURRENT,
  CLUSTER_LAYOUT_LAYOUT3,
  CLUSTER_DISPLAY_UNIFIED_PARAM,
  CLUSTER_LEGACY_SCREEN_MODE_PARAM,
  CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
  CLUSTER_SCREEN_MODE_DEFAULT,
  CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
  CLUSTER_SCREEN_MODE_LAYOUT3,
  CLUSTER_SCREEN_MODES,
  CLUSTER_SCREEN_MODE_PARAM,
  apply_display_mode_unification,
  cluster_screen_layout,
  migrate_legacy_display_mode,
  normalize_cluster_screen_mode,
  normalize_legacy_display_mode,
)


class FakeParams:
  def __init__(self, values):
    self.values = dict(values)

  def get(self, key):
    return self.values.get(key)

  def get_int(self, key):
    value = self.values.get(key)
    if isinstance(value, Exception):
      raise value
    if value is None:
      raise KeyError(key)
    return value

  def get_bool(self, key):
    return bool(self.values.get(key))

  def put_int(self, key, value):
    self.values[key] = value


@pytest.mark.parametrize("value, mode", [
  (0, 0), (1, 1), (2, 2), (6, 6), ("3", 3), (b"4", 4), (" 5 ", 5),
  (7, 1), (-1, 1), (None, 1), ("x", 1), (True, 1), (2.0, 2),
])
def test_legacy_display_mode_is_0_to_6_and_defaults_to_current(value, mode):
  assert normalize_legacy_display_mode(value) == mode


def test_only_0_4_8_10_11_12_are_selectable_and_retired_values_fall_back_to_default():
  assert CLUSTER_SCREEN_MODES == (0, 4, 8, 10, 11, 12)
  for mode in CLUSTER_SCREEN_MODES:
    assert normalize_cluster_screen_mode(mode) == mode
  for retired in (-1, 1, 2, 3, 5, 6, 7, 9, 13, "layout2", "navi", "debug", None, True):
    assert normalize_cluster_screen_mode(retired) == CLUSTER_SCREEN_MODE_DEFAULT
  assert normalize_cluster_screen_mode("layout2-map") == CLUSTER_SCREEN_MODE_LAYOUT2_MAP
  assert normalize_cluster_screen_mode("layout3") == CLUSTER_SCREEN_MODE_LAYOUT3
  assert cluster_screen_layout(CLUSTER_SCREEN_MODE_LAYOUT3) == CLUSTER_LAYOUT_LAYOUT3
  assert cluster_screen_layout(CLUSTER_SCREEN_MODE_LAYOUT2_MAP) == CLUSTER_LAYOUT_3PANEL_MAP
  for mode in (-1, 0, 1, 2, 3, 4, 5, 6, 7, 9):
    assert cluster_screen_layout(mode) == CLUSTER_LAYOUT_CURRENT


@pytest.mark.parametrize("screen, display, expected", [
  # display 1 / missing / unreadable: nothing to migrate, screen untouched
  (4, 1, (4, False, False)),
  (0, None, (0, False, False)),
  (8, "x", (8, False, False)),
  # display 0: panel dark -> ClusterHud off, screen kept for when it comes back
  (0, 0, (0, True, True)),
  (4, 0, (4, True, True)),
  (8, 0, (8, True, True)),
  # display 2 (3-panel): the map-less 3-panel is retired, so it lands on 8;
  # only the kept debug-graph-right screen (4) and screen 8 itself win
  (0, 2, (8, False, True)),
  (-1, 2, (8, False, True)),
  (5, 2, (8, False, True)),
  (6, 2, (8, False, True)),
  (7, 2, (8, False, True)),
  (8, 2, (8, False, True)),
  (1, 2, (8, False, True)),  # retired debug screen no longer wins
  (4, 2, (4, False, True)),
  # display 3 (3-panel+map): same, landing on screen 8
  (0, 3, (8, False, True)),
  (-1, 3, (8, False, True)),
  (6, 3, (8, False, True)),
  (8, 3, (8, False, True)),
  (2, 3, (8, False, True)),  # retired debug screen no longer wins
  (4, 3, (4, False, True)),
  # display 4-6 empty shells drew the current layout: screen kept, value consumed
  (0, 4, (0, False, True)),
  (4, 6, (4, False, True)),
  # the device's current combo (screen 4 debug graph2, display 1) must not change
  (CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT, 1, (CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT, False, False)),
])
def test_migration_table(screen, display, expected):
  assert migrate_legacy_display_mode(screen, display) == expected


def test_apply_unification_writes_display_mode_and_is_idempotent():
  # old device: screen 0 + pre-unification display 2 (3-panel) -> unified 8
  params = FakeParams({CLUSTER_LEGACY_SCREEN_MODE_PARAM: 0, CLUSTER_SCREEN_MODE_PARAM: 2, CLUSTER_HUD_PARAM: 1})
  assert apply_display_mode_unification(params)
  assert params.values[CLUSTER_SCREEN_MODE_PARAM] == 8
  assert params.values[CLUSTER_DISPLAY_UNIFIED_PARAM] == 1
  assert params.values[CLUSTER_HUD_PARAM] == 1
  # second boot: marker set, and a later manual display change is not overridden
  params.values[CLUSTER_SCREEN_MODE_PARAM] = 4
  assert not apply_display_mode_unification(params)
  assert params.values[CLUSTER_SCREEN_MODE_PARAM] == 4


def test_apply_unification_keeps_current_screen_mode_number():
  # device already on the screen-mode selector (display reset to 1): number preserved
  params = FakeParams({CLUSTER_LEGACY_SCREEN_MODE_PARAM: 10, CLUSTER_SCREEN_MODE_PARAM: 1, CLUSTER_HUD_PARAM: 1})
  assert apply_display_mode_unification(params)
  assert params.values[CLUSTER_SCREEN_MODE_PARAM] == 10


def test_apply_unification_display_off_turns_cluster_hud_off_once():
  params = FakeParams({CLUSTER_LEGACY_SCREEN_MODE_PARAM: 8, CLUSTER_SCREEN_MODE_PARAM: 0, CLUSTER_HUD_PARAM: 1})
  assert apply_display_mode_unification(params)
  assert params.values[CLUSTER_HUD_PARAM] == 0
  assert params.values[CLUSTER_SCREEN_MODE_PARAM] == 8
  # user turns the HUD back on: the consumed legacy value must not turn it off again
  params.values[CLUSTER_HUD_PARAM] = 1
  assert not apply_display_mode_unification(params)
  assert params.values[CLUSTER_HUD_PARAM] == 1


def test_apply_unification_tolerates_missing_params():
  assert not apply_display_mode_unification(None)
  params = FakeParams({})
  assert apply_display_mode_unification(params)
  assert params.values[CLUSTER_SCREEN_MODE_PARAM] == 0
  assert params.values[CLUSTER_DISPLAY_UNIFIED_PARAM] == 1


@pytest.fixture
def cluster_autorun(monkeypatch):
  params_module = types.ModuleType("openpilot.common.params")
  params_module.Params = lambda *_args, **_kwargs: pytest.fail("tests pass their own params")
  hardware_module = types.ModuleType("openpilot.system.hardware")
  hardware_module.TICI = False
  monkeypatch.setitem(sys.modules, "openpilot.common.params", params_module)
  monkeypatch.setitem(sys.modules, "openpilot.system.hardware", hardware_module)
  module_name = "openpilot.selfdrive.carrot.cluster_autorun"
  monkeypatch.delitem(sys.modules, module_name, raising=False)
  return importlib.import_module(module_name)


def test_autorun_output_gate_no_longer_reads_display_mode(cluster_autorun):
  onroad = {"IsOnroad": True, "ClusterHudDebug": 0}
  assert cluster_autorun._hud_output_allowed(FakeParams(onroad))
  # a stale legacy 0 no longer darkens the panel by itself; migration folds it into ClusterHud
  assert cluster_autorun._hud_output_allowed(FakeParams({**onroad, CLUSTER_SCREEN_MODE_PARAM: 0}))
  parked = FakeParams({"IsOnroad": False, "ClusterHudDebug": 0})
  assert not cluster_autorun._hud_output_allowed(parked)
  assert cluster_autorun._hud_output_off_reason(parked) == "ClusterHudDebug=0 and IsOnroad=0"


def test_unified_param_registered_and_legacy_screen_mode_leaves_the_settings_ui():
  keys = (ROOT / "common" / "params_keys.h").read_text(encoding="utf-8")
  assert '{"ClusterHudDisplayMode", {PERSISTENT, INT, "0"}},' in keys
  assert '{"ClusterHudDisplayUnified", {PERSISTENT, INT, "0"}},' in keys
  assert '{"ClusterHudScreenMode", {PERSISTENT, INT, "0"}},' in keys  # needed to migrate old devices
  catalog = json.loads((ROOT / "selfdrive" / "carrot_settings.json").read_text(encoding="utf-8"))
  assert CLUSTER_LEGACY_SCREEN_MODE_PARAM not in json.dumps(catalog)
  assert CLUSTER_SCREEN_MODE_PARAM == "ClusterHudDisplayMode"


def test_display_mode_selector_exposes_only_0_4_8_10():
  catalog = json.loads((ROOT / "selfdrive" / "carrot_settings.json").read_text(encoding="utf-8"))
  entries = []

  def walk(x):
    if isinstance(x, dict):
      if x.get("name") == CLUSTER_SCREEN_MODE_PARAM and "default" in x:
        entries.append(x)
      for v in x.values():
        walk(v)
    elif isinstance(x, list):
      for v in x:
        walk(v)
  walk(catalog)
  assert len(entries) == 1
  entry = entries[0]
  assert (entry["min"], entry["max"], entry["default"], entry["control"]) == (0, 12, 0, "select")
  assert entry["values"] == [0, 4, 8, 10, 11, 12]
  for locale in ("ko", "en", "zh"):
    assert len(entry["options"][locale]) == len(entry["values"])
  for field, lines in (
    ("descr", ("0: 기본", "4: 디버그(그래프2)", "8: 3단+네비지도", "10: 레이아웃3", "11: HLV 클러스터", "12: HLV + AR")),
    ("edescr", ("0: Default", "4: Debug (graph2)", "8: 3-panel + nav map", "10: Layout 3", "11: HLV cluster", "12: HLV + AR")),
    ("cdescr", ("0: 默认", "4: 调试(图表2)", "8: 三段+导航地图", "10: 布局3", "11: HLV 仪表", "12: HLV + AR")),
  ):
    for line in lines:
      assert line in entry[field], field
    for retired in ("-1:", "1:", "2:", "3:", "5:", "6:", "7:", "9:"):
      assert not any(line.startswith(retired) for line in entry[field].splitlines()), (field, retired)
