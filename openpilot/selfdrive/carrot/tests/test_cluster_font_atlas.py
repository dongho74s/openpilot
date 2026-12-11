"""Cluster HUD font atlas memory budgets.

The Korean font atlas was the largest single reducible allocation in the
external-monitor (cluster HUD) process: at base size 32 it packed into an
8192x4096 atlas (32 MiB GPU) and kept ~8.8 MiB of glyph bitmaps resident in
Font.glyphs for the process lifetime (~40.8 MiB total). At base size 24 it
packs into 4096x4096 (16 MiB) with ~5.2 MiB of glyph bitmaps (~21.2 MiB),
saving ~19.6 MiB. The main font (160px, 95 ASCII glyphs) is 2048x1024
(2 MiB) and stays: the clean-UI speed number is drawn at 160px.

The full 11,940-glyph Korean set must stay: navigation road names are
arbitrary Korean from the phone, so subsetting to the literals used in code
would render unseen street names as blank. These tests therefore guard the
base size, the measured atlas budgets (using the same padding LoadFontEx
uses), and that every Korean character used by cluster UI source is covered
by the codepoint set.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

import cluster_renderer  # noqa: E402
from cluster_renderer import ClusterUiRenderer  # noqa: E402

MIB = 1024 * 1024
# LoadFontEx packs glyphs with 4px padding (verified against the real
# renderer: base 32 produced an 8192x4096 atlas, matching GenImageFontAtlas
# with padding 4, not 0).
LOAD_FONT_EX_PADDING = 4

# Budget: Korean atlas 4096x4096 = 16 MiB, main atlas 2048x1024 = 2 MiB.
KOREAN_ATLAS_BUDGET_MIB = 16.0
MAIN_ATLAS_BUDGET_MIB = 2.0


def test_korean_font_base_size_is_24():
  # 32px -> 8192x4096 (32 MiB). 24px -> 4096x4096 (16 MiB). 28px also packs
  # to 16 MiB on padding-4 raylib but saves nothing on padding-0 builds,
  # so 24px is the robust choice. Largest Korean text on screen is 34px
  # ("후진"); typical road names are 20-28px.
  assert cluster_renderer.KOREAN_FONT_BASE_SIZE == 24


def _atlas_size_mib(font_path: Path, base_size: int, codepoints) -> float:
  import pyray as rl

  raw = font_path.read_bytes()
  # NOTE: pyray's wrapper leaves already-cast pointers alone, but the
  # underlying arrays must stay alive in named variables: a bare
  # ffi.cast() of a temporary array dangles once the array is collected
  # (that segfaulted LoadFontData). Keep both arrays referenced.
  raw_buf = rl.ffi.new("unsigned char[]", raw)
  data_buf = rl.ffi.cast("unsigned char *", raw_buf)
  if codepoints:
    cp_buf = rl.ffi.new("int[]", list(codepoints))
    glyphs = rl.ffi.cast("int *", cp_buf)
    count = len(codepoints)
  else:
    glyphs = rl.ffi.NULL
    count = 0
  data = rl.load_font_data(data_buf, len(raw), base_size, glyphs, count, rl.FontType.FONT_DEFAULT)
  try:
    recs = rl.ffi.new("Rectangle **")
    atlas = rl.gen_image_font_atlas(data, recs, count if count else 95, base_size, LOAD_FONT_EX_PADDING, 0)
    try:
      return atlas.width * atlas.height / MIB
    finally:
      rl.unload_image(atlas)
  finally:
    rl.unload_font_data(data, count if count else 95)


def test_font_atlas_budgets():
  font_path = cluster_renderer.KAIGEN_GOTHIC_KR_BOLD_FONT_PATH
  if not font_path.exists():
    pytest.skip(f"Korean font file missing: {font_path}")
  korean_mib = _atlas_size_mib(font_path, cluster_renderer.KOREAN_FONT_BASE_SIZE,
                               ClusterUiRenderer._navi_font_codepoints())
  assert korean_mib <= KOREAN_ATLAS_BUDGET_MIB, f"Korean atlas {korean_mib:.1f} MiB exceeds budget"
  main_mib = _atlas_size_mib(font_path, 160, None)
  assert main_mib <= MAIN_ATLAS_BUDGET_MIB, f"main atlas {main_mib:.1f} MiB exceeds budget"
  assert korean_mib + main_mib <= KOREAN_ATLAS_BUDGET_MIB + MAIN_ATLAS_BUDGET_MIB


def test_korean_codepoints_cover_cluster_ui_literals():
  covered = set(ClusterUiRenderer._navi_font_codepoints())
  sources = [
    CLUSTER_DIR / "cluster_renderer.py",
    CLUSTER_DIR / "cluster_live.py",
    CLUSTER_DIR / "cluster_navi.py",
    CLUSTER_DIR / "cluster_navi_overlay.py",
    CLUSTER_DIR / "cluster_ui.py",
  ]
  hangul = re.compile(r"[\u3131-\u318E\uAC00-\uD7A3]")
  missing: dict[str, list[str]] = {}
  for path in sources:
    if not path.exists():
      continue
    for char in sorted(set(hangul.findall(path.read_text(encoding="utf-8")))):
      if ord(char) not in covered:
        missing.setdefault(path.name, []).append(char)
  assert not missing, f"Korean chars used by cluster UI but missing from font codepoints: {missing}"


def test_korean_font_load_uses_base_size_constant(monkeypatch):
  renderer = object.__new__(ClusterUiRenderer)
  load_args = []
  loaded = [type("Font", (), {"texture": type("Tex", (), {"id": 2})()})()]
  monkeypatch.setattr(cluster_renderer.rl, "set_trace_log_level", lambda _level: None)
  monkeypatch.setattr(
    cluster_renderer.rl, "load_font_ex",
    lambda *args: load_args.append(args) or loaded.pop(0),
  )
  monkeypatch.setattr(cluster_renderer.rl, "set_texture_filter", lambda *_args: None)
  renderer._load_korean_font()
  assert load_args[0][1] == cluster_renderer.KOREAN_FONT_BASE_SIZE
  assert load_args[0][3] == len(ClusterUiRenderer._navi_font_codepoints())
