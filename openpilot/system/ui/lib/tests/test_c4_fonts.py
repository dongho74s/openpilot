"""C4 font selection/coverage without loading a window or device services."""
import ast
import re
import sys
from enum import StrEnum
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.system.ui.lib.tests.test_raylib_text import UI_DIR, load_definitions


def test_coverage_uses_one_bit_per_codepoint_and_handles_supplementary_characters():
  from openpilot.system.ui.lib.glyph_coverage import GlyphCoverage
  coverage = GlyphCoverage()
  for cp in (-1, 0x110000):
    coverage.add(cp)
  assert not coverage and coverage.supports("\t\r\n")
  for cp in range(0xac00, 0xd7a4):
    coverage.add(cp)
  assert len(coverage) <= 8192 and coverage.supports("가한글힣")
  assert not coverage.supports("ㄱ") and not coverage.supports("🎧")
  coverage.add(ord("🎧"))
  assert coverage.supports("한🎧") and not coverage.supports("🎨")


def application_scope(big=False, font_dir=Path("/nonexistent/fonts")):
  # pyray's Font is a constructor function, not a class: annotations like `rl.Font | None` must fail here as on the device
  scope = {"BIG_UI": big, "StrEnum": StrEnum, "rl": SimpleNamespace(Font=lambda *a: None), "Path": Path,
           "FONT_SOURCE_EXTS": (".ttf", ".otf"), "WANTED_SOURCE": font_dir / "wanted" / "WantedSans-SemiBold.ttf"}
  path = UI_DIR / "lib/application.py"
  load_definitions(path, scope, {"FontWeight", "font_fallback"})
  tree = ast.parse(path.read_text())
  app = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "GuiApplication")
  names = {"font_supports_text", "_resolve_font_path", "_font_codepoints", "_load_font_path"}
  methods = [n for n in app.body if isinstance(n, ast.FunctionDef) and n.name in names]
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), "exec"), scope)
  return scope


def lazy_fonts(scope):
  tree = ast.parse((UI_DIR / "lib/application.py").read_text())
  node = next(n for n in tree.body if isinstance(n, ast.Assign) and any(getattr(t, "id", "") == "LAZY_FONTS" for t in n.targets))
  exec(compile(ast.Module(body=[node], type_ignores=[]), "application.py", "exec"), scope)
  return scope["LAZY_FONTS"]


def font(texture_id, chars, empty=""):
  chars = sorted(set(chars) | set(empty))
  return SimpleNamespace(texture=SimpleNamespace(id=texture_id), glyphCount=len(chars),
                         glyphs=[SimpleNamespace(value=ord(c), advanceX=0 if c in empty else 10) for c in chars],
                         recs=[SimpleNamespace(width=0 if c in empty else 10, height=0 if c in empty else 10) for c in chars])


@pytest.fixture
def fonts(monkeypatch):
  scope = application_scope()
  weights = scope["FontWeight"]
  latin = "".join(map(chr, range(32, 127))) + "é°–"
  normal = font(1, latin, empty="한글힣가⚙中")
  korean = font(2, latin + "한글힣ㄱㅏ", empty="가⚙中")
  unifont = font(3, latin + "한글힣ㄱㅏ가⚙中\ufffd")
  loaded = {weights.NORMAL: normal, weights.KOREAN: korean, weights.UNIFONT: unifont}
  app = SimpleNamespace(_font_coverage={}, has_font=lambda w: w in loaded, font=loaded.__getitem__)
  app.font_supports_text = lambda f, t: scope["font_supports_text"](app, f, t)
  app.font_weight_supports_text = lambda w, t: app.has_font(w) and app.font_supports_text(app.font(w), t)
  scope["gui_app"] = app
  monkeypatch.setitem(sys.modules, "openpilot.system.ui.lib.emoji", SimpleNamespace(
    find_emoji=lambda t: [(m.start(), m.end(), m.group()) for m in re.finditer("🙂", t)]))
  return SimpleNamespace(**scope, normal=normal, korean=korean, unifont=unifont, loaded=loaded)


def test_c4_all_text_roles_share_wanted_sans_semibold_and_load_only_three_atlases():
  weights = application_scope()["FontWeight"]
  for role in ("NORMAL", "MEDIUM", "BOLD", "SEMI_BOLD", "PRETENDARD", "DISPLAY", "DISPLAY_REGULAR", "ROMAN"):
    assert getattr(weights, role) == "WantedSans-SemiBold.fnt"
  assert {w.value for w in weights} == {"WantedSans-SemiBold.fnt", "WantedSans-KR-SemiBold.fnt",
                                        "WantedSans-KR-All-SemiBold.fnt", "unifont.fnt"}
  scope = application_scope()
  assert set(lazy_fonts(scope)) == {weights.KOREAN_ALL, weights.UNIFONT}   # startup loads the other two


def test_big_ui_keeps_existing_fonts():
  w = application_scope(big=True)["FontWeight"]
  assert w.NORMAL == w.ROMAN == w.DISPLAY_REGULAR == "Inter-Regular.fnt"
  assert w.MEDIUM == "Inter-Medium.fnt"
  assert w.SEMI_BOLD == "Inter-SemiBold.fnt"
  assert w.BOLD == "Inter-Bold.fnt"
  assert w.DISPLAY == w.KOREAN == "KaiGenGothicKR-Bold.fnt"
  assert w.KOREAN_ALL is w.KOREAN   # an alias: the big UI has no separate full-Hangul atlas to defer
  assert w.PRETENDARD == "Pretendard-SemiBold.fnt"
  scope = application_scope(big=True)
  assert lazy_fonts(scope) == (w.UNIFONT,)


@pytest.mark.parametrize("text,target", [
  ("100 MAX 00:00", "normal"), ("Café 35°", "normal"), ("한글 100", "korean"),
  ("힣 ㄱㅏ", "korean"), ("가", "unifont"), ("한글 ⚙", "unifont"), ("中", "unifont"),
  ("한글\n100\t", "korean"), ("AB🙂한글", "korean"), ("🙂", "normal"),
  ("한글".encode(), "korean"), (b"\xff", "unifont"), (None, "normal"), ("", "normal"),
])
def test_actual_coverage_not_codepoint_presence_selects_font(fonts, text, target):
  assert fonts.font_fallback(fonts.normal, text) is getattr(fonts, target)


def test_wrapped_elided_and_emoji_fragments_keep_the_selected_font(fonts):
  for whole, chosen in [("ABCDEFG한글", fonts.korean), ("AB🙂한글", fonts.korean), ("AB⚙", fonts.unifont)]:
    selected = fonts.font_fallback(fonts.normal, whole)
    assert selected is chosen
    for fragment in ("AB", "CD", "...", ""):
      assert fonts.font_fallback(selected, fragment) is selected


def test_coverage_cached_and_bootstrap_missing_fallbacks_safe(fonts):
  assert not fonts.gui_app.font_supports_text(fonts.normal, "한글")
  coverage = fonts.gui_app._font_coverage[1]
  assert fonts.gui_app.font_supports_text(fonts.normal, "A\n\t")
  assert fonts.gui_app._font_coverage[1] is coverage
  fonts.loaded.pop(fonts.FontWeight.KOREAN)
  fonts.loaded.pop(fonts.FontWeight.UNIFONT)
  assert fonts.font_fallback(fonts.normal, "한글") is fonts.normal


def test_missing_wanted_atlases_load_the_wanted_source_before_scons_runs(tmp_path):
  scope = application_scope(font_dir=tmp_path)
  for name in ("WantedSans-SemiBold.fnt", "WantedSans-KR-SemiBold.fnt"):
    atlas = tmp_path / name
    assert scope["_resolve_font_path"](None, atlas) == atlas  # no source either: keep the path, raylib logs it
  source = tmp_path / "wanted" / "WantedSans-SemiBold.ttf"
  source.parent.mkdir()
  source.touch()
  for name in ("WantedSans-SemiBold.fnt", "WantedSans-KR-SemiBold.fnt"):
    atlas = tmp_path / name
    assert scope["_resolve_font_path"](None, atlas) == source
    atlas.touch()
    assert scope["_resolve_font_path"](None, atlas) == atlas
  # Other atlases still fall back to a TTF next to them.
  (tmp_path / "Inter-Bold.ttf").touch()
  assert scope["_resolve_font_path"](None, tmp_path / "Inter-Bold.fnt") == tmp_path / "Inter-Bold.ttf"


def test_source_fallback_sizes_and_hangul_are_bounded():
  scope = application_scope()
  w = scope["FontWeight"]
  app = SimpleNamespace(_font_codepoints=lambda weight: scope["_font_codepoints"](None, weight))
  calls = []
  scope["rl"].ffi = SimpleNamespace(new=lambda _, v: v, cast=lambda _, v: v)
  scope["rl"].load_font_ex = lambda path, size, cps, count: calls.append((size, set(cps), count))
  for weight in (w.NORMAL, w.KOREAN, w.UNIFONT):
    scope["_load_font_path"](app, Path("wanted/WantedSans-SemiBold.ttf"), weight)
  assert [c[0] for c in calls] == [200, 48, 16]
  hangul = set(range(0xAC00, 0xD7A4))
  assert not hangul & calls[0][1]
  assert hangul <= calls[1][1]
  assert len(calls[1][1]) < 12000
  assert {0x1100, 0x1161, 0x3131, 0x4E2D} <= calls[2][1]


def test_generator_and_scons_build_both_wanted_atlases_outside_the_generic_glob():
  fonts = UI_DIR.parents[1] / "selfdrive/assets/fonts"
  generator = (fonts / "process_wanted.py").read_text()
  build = (UI_DIR.parents[1] / "selfdrive/ui/SConscript").read_text()
  assert 'LATIN_STEM = "WantedSans-SemiBold"' in generator
  assert 'KOREAN_STEM = "WantedSans-KR-SemiBold"' in generator
  assert 'KOREAN_ALL_STEM = "WantedSans-KR-All-SemiBold"' in generator
  assert 'action=f"python3 {wanted_generator}"' in build
  for name in ("WantedSans-SemiBold.fnt", "WantedSans-SemiBold.png", "WantedSans-KR-SemiBold.fnt",
               "WantedSans-KR-SemiBold.png", "WantedSans-KR-All-SemiBold.fnt", "WantedSans-KR-All-SemiBold.png",
               "fonts/wanted/WantedSans-SemiBold.ttf"):
    assert name in build
  # The source must stay out of the generic Glob("fonts/*.ttf"): otherwise the bundled atlases rebuild.
  assert not list(fonts.glob("WantedSans*.ttf"))
  assert (fonts / "wanted/WantedSans-SemiBold.ttf").exists() and (fonts / "wanted/OFL.txt").exists()
  assert "process_korean" not in build


@pytest.mark.parametrize("name", ["preview_offroad.py", "preview_new_ui.py"])
def test_korean_ui_previews_load_fallback_atlases(name):
  path = UI_DIR.parents[1] / "selfdrive/ui/mici/tests" / name
  tree = ast.parse(path.read_text())
  call = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
              and n.func.attr == "init_window")
  weights = next(k.value.elts for k in call.keywords if k.arg == "font_weights")
  assert {w.attr for w in weights} >= {"DISPLAY", "KOREAN", "UNIFONT"}


def test_unifont_loads_only_when_a_text_needs_it_and_glyph_images_are_released(tmp_path, monkeypatch):
  chars = [(20013, 16), (65, 8), (32, 0)]   # 中, A and a space that only advances
  (tmp_path / "unifont.fnt").write_text("info face=x\n" + "".join(
    f"char id={c} x=0 y=0 width={width} height={16 if width else 0} xoffset=0 yoffset=0 xadvance={width or 8}\n"
    for c, width in chars))
  scope = application_scope(font_dir=tmp_path)
  path = UI_DIR / "lib/application.py"
  load_definitions(path, scope, {"bmfont_coverage", "release_glyph_images"})
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "GuiApplication")
  methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in {"font", "has_font", "font_weight_supports_text"}]
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), "exec"), scope)
  w = scope["FontWeight"]
  scope["FONT_DIR"] = tmp_path
  normal, korean, unifont = font(1, "AB "), font(2, "AB 한글"), font(3, "AB 中")
  loads = []

  class App:
    font, has_font, font_weight_supports_text = scope["font"], scope["has_font"], scope["font_weight_supports_text"]
    font_supports_text = scope["font_supports_text"]
    _fonts, _lazy_fonts, _file_coverage, _font_coverage = {w.NORMAL: normal, w.KOREAN: korean}, {w.UNIFONT}, {}, {}

    def _load_fonts(self, weights, include_normal=True):
      loads.append((tuple(weights), include_normal))
      self._fonts[w.UNIFONT] = unifont

  app = App()
  scope["gui_app"] = app
  monkeypatch.setitem(sys.modules, "openpilot.system.ui.lib.emoji", SimpleNamespace(find_emoji=lambda t: []))
  assert scope["font_fallback"](normal, "한글 AB") is korean and loads == []
  assert scope["font_fallback"](normal, "한") is korean and loads == []
  assert scope["font_fallback"](normal, "中 A") is unifont and loads == [((w.UNIFONT,), False)]
  assert scope["font_fallback"](normal, "中") is unifont and len(loads) == 1

  freed = []
  null = object()
  images = [SimpleNamespace(data=object(), width=4, height=4), SimpleNamespace(data=null, width=0, height=0)]
  scope["rl"] = SimpleNamespace(ffi=SimpleNamespace(NULL=null), unload_image=freed.append)
  scope["release_glyph_images"](SimpleNamespace(glyphCount=2, glyphs=[SimpleNamespace(image=i) for i in images]))
  assert freed == [images[0]] and images[0].data is null and images[0].width == images[0].height == 0


def test_rare_hangul_loads_the_full_atlas_only_when_a_text_has_a_syllable_outside_ks_x_1001(tmp_path, monkeypatch):
  (tmp_path / "WantedSans-KR-All-SemiBold.fnt").write_text("info face=x\n" + "".join(
    f"char id={ord(c)} x=0 y=0 width=10 height=10 xoffset=0 yoffset=0 xadvance=10\n" for c in "AB 한글똠햏"))
  (tmp_path / "unifont.fnt").write_text("info face=x\n" + "".join(
    f"char id={ord(c)} x=0 y=0 width=8 height=16 xoffset=0 yoffset=0 xadvance=8\n" for c in "AB 한글똠햏中"))
  scope = application_scope(font_dir=tmp_path)
  path = UI_DIR / "lib/application.py"
  load_definitions(path, scope, {"bmfont_coverage"})
  tree = ast.parse(path.read_text())
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "GuiApplication")
  methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in {"font", "has_font", "font_weight_supports_text"}]
  exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), "exec"), scope)
  w = scope["FontWeight"]
  scope["FONT_DIR"] = tmp_path
  normal, korean = font(1, "AB "), font(2, "AB 한글")
  every, unifont = font(3, "AB 한글똠햏"), font(4, "AB 한글똠햏中")
  loads = []

  class App:
    font, has_font, font_weight_supports_text = scope["font"], scope["has_font"], scope["font_weight_supports_text"]
    font_supports_text = scope["font_supports_text"]
    _fonts, _lazy_fonts, _file_coverage, _font_coverage = {w.NORMAL: normal, w.KOREAN: korean}, {w.KOREAN_ALL, w.UNIFONT}, {}, {}

    def _load_fonts(self, weights, include_normal=True):
      loads.append(tuple(weights))
      self._fonts[weights[0]] = every if weights[0] == w.KOREAN_ALL else unifont

  scope["gui_app"] = App()
  monkeypatch.setitem(sys.modules, "openpilot.system.ui.lib.emoji", SimpleNamespace(find_emoji=lambda t: []))
  assert scope["font_fallback"](normal, "한글 AB") is korean and loads == []
  # A rare syllable keeps the whole label in Wanted Sans: the full atlas, never the pixel unifont.
  assert scope["font_fallback"](normal, "똠 한글") is every and loads == [(w.KOREAN_ALL,)]
  assert scope["font_fallback"](normal, "햏") is every and len(loads) == 1
  assert scope["font_fallback"](normal, "中") is unifont and loads == [(w.KOREAN_ALL,), (w.UNIFONT,)]


def test_a_lazy_font_without_its_built_atlas_still_loads_from_the_source_font_on_first_use(tmp_path):
  # Big UI language picker before SCons built unifont.fnt: the font used to load eagerly from unifont.otf
  (tmp_path / "unifont.otf").write_bytes(b"x")
  scope = application_scope(big=True, font_dir=tmp_path)
  scope["Iterable"] = __import__("collections.abc").abc.Iterable
  path = UI_DIR / "lib/application.py"
  cls = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef) and n.name == "GuiApplication")
  names = {"_load_fonts", "font", "has_font", "font_weight_supports_text"}
  exec(compile(ast.Module(body=[n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names],
                          type_ignores=[]), str(path), "exec"), scope)
  scope.update(LAZY_FONTS=lazy_fonts(scope), FONT_DIR=tmp_path, release_glyph_images=lambda f: None,
               trim_heap=lambda: None, cloudlog=SimpleNamespace(warning=lambda *_: None))
  w = scope["FontWeight"]
  loaded = []

  class App:
    _load_fonts, font, has_font = scope["_load_fonts"], scope["font"], scope["has_font"]
    font_weight_supports_text, font_supports_text = scope["font_weight_supports_text"], scope["font_supports_text"]
    _resolve_font_path = scope["_resolve_font_path"]

    def __init__(self):
      self._fonts, self._lazy_fonts, self._file_coverage, self._font_coverage = {}, set(), {}, {}

    def _load_font_path(self, font_path, weight):
      loaded.append(font_path.name)
      return font(len(loaded), "AB 中")

    def _font_texture_valid(self, f):
      return False

  app = App()
  app._load_fonts()
  assert "unifont.otf" not in loaded and app.has_font(w.UNIFONT)
  assert app.font_weight_supports_text(w.UNIFONT, "中") and loaded[-1] == "unifont.otf"
  assert app.font(w.UNIFONT) is app._fonts[w.UNIFONT]
