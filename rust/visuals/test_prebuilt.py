"""The tracked ARM64 build must match the sources and load without a local build."""
import json
from pathlib import Path
import platform
import re
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build import PREBUILT, sha256, source_hashes

from openpilot.common import visuals

BINARY = PREBUILT / "_carrot_visuals.so"


def test_prebuilt_matches_sources():
  manifest = json.loads((PREBUILT / "manifest.json").read_text())
  assert manifest["sha256"] == sha256(BINARY)
  assert manifest["sources"] == source_hashes(), "run build.py --arm64 --install-prebuilt"
  assert visuals.PREBUILT == BINARY


def test_prebuilt_has_no_builder_paths():
  assert not re.findall(rb"/(?:home|root|Users)/[^\0]{0,80}", BINARY.read_bytes())


def test_abi_matches_source():
  source = (Path(__file__).parent / "src/lib.rs").read_text()
  assert f'm.add("ABI", {visuals.ABI})' in source


@pytest.fixture
def no_local(monkeypatch):
  monkeypatch.setenv("CARROT_RUST_VISUALS", "all")
  monkeypatch.setitem(sys.modules, visuals.MODULE, None)  # import raises ImportError
  monkeypatch.delattr("openpilot.common._carrot_visuals", raising=False)
  reports = []
  monkeypatch.setattr(visuals, "_report", lambda *args: reports.append(args))
  return reports


@pytest.mark.skipif(sys.platform != "linux" or platform.machine() != "aarch64", reason="ARM64 Linux binary")
def test_prebuilt_loads(no_local):
  module = visuals.native_visuals("ui")
  assert module is not None and module.ABI == visuals.ABI
  assert visuals.native_visuals("web") is module
  assert [r[1:] for r in no_local] == [(True, "prebuilt")] * 2
  assert json.loads(module.json_bytes({"a": [1, "가"]})) == {"a": [1, "가"]}


def test_unusable_prebuilt_falls_back(no_local, monkeypatch, tmp_path):
  broken = tmp_path / "_carrot_visuals.so"
  broken.write_bytes(b"not a library")
  monkeypatch.setattr(visuals, "PREBUILT", broken)
  monkeypatch.setattr(visuals.sys, "platform", "linux")
  monkeypatch.setattr(visuals.platform, "machine", lambda: "aarch64")
  assert visuals.native_visuals("ui") is None
  assert no_local[0][:2] == ("ui", False) and "prebuilt:" in no_local[0][2]


def test_other_platforms_skip_prebuilt(no_local, monkeypatch):
  monkeypatch.setattr(visuals.platform, "machine", lambda: "x86_64")
  monkeypatch.setattr(visuals, "_load_prebuilt", lambda: pytest.fail("wrong architecture"))
  assert visuals.native_visuals("ui") is None
