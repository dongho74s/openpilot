import importlib
import sys

import pytest


@pytest.fixture
def boot_dim(monkeypatch, tmp_path):
  module = importlib.import_module("openpilot.selfdrive.carrot.cluster_boot_dim")
  monkeypatch.setattr(module, "PARAMS_DIR", tmp_path)
  monkeypatch.setattr(module, "RETRY_S", 0.0)
  monkeypatch.setitem(sys.modules, "cluster_wifi_protocol",
                      type(sys)("cluster_wifi_protocol"))
  sys.modules["cluster_wifi_protocol"].load_config = lambda: None
  return module


def test_boot_dim_turns_the_panel_off_once_it_appears(boot_dim, tmp_path, monkeypatch):
  (tmp_path / "ClusterHud").write_text("1")
  calls = []

  def dim_once(product):
    calls.append(product)
    return len(calls) >= 3   # the panel shows up on the third look

  monkeypatch.setattr(boot_dim, "_dim_once", dim_once)
  assert boot_dim.main() == 0
  assert calls == [0x0092] * 3


@pytest.mark.parametrize("value", [None, "0", "junk"])
def test_boot_dim_leaves_a_disabled_hud_alone(boot_dim, tmp_path, monkeypatch, value):
  if value is not None:
    (tmp_path / "ClusterHud").write_text(value)
  monkeypatch.setattr(boot_dim, "_dim_once", lambda _product: pytest.fail("a disabled HUD must not be touched"))
  assert boot_dim.main() == 0


def test_boot_dim_leaves_an_s3_bridge_to_autorun(boot_dim, tmp_path, monkeypatch):
  (tmp_path / "ClusterHud").write_text("1")
  sys.modules["cluster_wifi_protocol"].load_config = lambda: {"version": 1}
  monkeypatch.setattr(boot_dim, "_dim_once", lambda _product: pytest.fail("the S3 bridge is autorun's"))
  assert boot_dim.main() == 0


def test_boot_dim_gives_up_when_the_panel_never_appears(boot_dim, tmp_path, monkeypatch):
  (tmp_path / "ClusterHud").write_text("1")
  monkeypatch.setattr(boot_dim, "BOOT_DIM_WINDOW_S", 0.05)
  monkeypatch.setattr(boot_dim, "_dim_once", lambda _product: False)
  assert boot_dim.main() == 1
