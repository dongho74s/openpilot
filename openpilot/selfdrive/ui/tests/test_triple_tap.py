"""Three taps on the road view: what counts as one, and what the two screens do with them."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pyray as rl
import pytest

from openpilot.selfdrive.ui.triple_tap import TAP_S, TripleTap
from openpilot.system.ui import widgets
from openpilot.system.ui.lib.application import MouseEvent, MousePos

UI_DIR = Path(__file__).resolve().parents[1]
WIDTH = 536


def event(t, x=100., y=100., kind="press", slot=0):
  return MouseEvent(MousePos(x, y), slot, kind == "press", kind == "release", kind != "release", t)


def tap(t, x=100., y=100., hold=.08, wobble=0., slot=0):
  return [event(t, x, y, "press", slot), event(t + hold / 2, x + wobble, y, "move", slot), event(t + hold, x + wobble, y, "release", slot)]


def run(taps, *batches, allowed=True):
  return [taps.update(batch, lambda _: allowed) for batch in batches]


def test_the_third_tap_makes_one_bookmark():
  taps = TripleTap(WIDTH)
  assert run(taps, tap(0), tap(.3), tap(.6)) == [False, False, True]
  assert run(taps, tap(.9), tap(1.2), tap(1.5)) == [False, False, False]     # the same burst goes on
  assert taps.extra(1.9) and not taps.extra(2.2)
  assert run(taps, tap(3), tap(3.3), tap(3.6)) == [False, False, True]       # a new one after a pause


def test_all_of_it_in_one_slow_frame():
  assert TripleTap(WIDTH).update(tap(0) + tap(.2) + tap(.4), lambda _: True)


def test_the_three_may_be_anywhere():
  assert run(TripleTap(WIDTH), tap(0, 20, 20), tap(.3, 500, 200), tap(.6, 260, 120))[-1]


def test_within_a_second_whatever_the_rhythm():
  assert run(TripleTap(WIDTH), tap(0), tap(.67), tap(.85))[-1]
  assert run(TripleTap(WIDTH), tap(0), tap(.7), tap(1.4), tap(1.6), tap(1.8)) == [False, False, False, True, False]     # the last three


@pytest.mark.parametrize("batches", [
  (tap(0), tap(.3)),                                               # two
  (tap(0), tap(.55), tap(1.1)),                                    # not within a second
  (tap(0), tap(.3), tap(.6, hold=TAP_S + .1)),                     # the third held
  (tap(0), tap(.3, wobble=.07 * WIDTH), tap(.6)),                  # a swipe in between
  (tap(0), tap(.3, slot=1), tap(.6)),                              # a second finger
  (tap(0), tap(.3), [event(.6), event(.7)], [event(.72, kind="release")]),   # the touch before never ended: one tap only
])
def test_not_a_bookmark(batches):
  assert not any(run(TripleTap(WIDTH), *batches))


def test_a_finger_in_a_moving_car_wobbles():
  assert run(TripleTap(WIDTH), tap(0, wobble=25), tap(.3, wobble=-25), tap(.6, wobble=25))[-1]     # pages move from 12 px on


def test_taps_elsewhere_do_not_count():
  taps = TripleTap(WIDTH)
  run(taps, tap(0), tap(.3))
  assert run(taps, tap(.6), allowed=False) == [False] and taps.burst(event(.8)) == []
  assert run(taps, tap(.8), tap(.95)) == [False, False]
  # A tap that began on the road view may end after the view has gone.
  run(taps, tap(3), tap(3.3), [event(3.6)])
  assert run(taps, [event(3.7, kind="release")], allowed=False) == [True]


def test_only_a_quick_tap_goes_on_with_the_others():
  taps = TripleTap(WIDTH)
  assert taps.burst(event(0)) == []
  run(taps, tap(0, 10, 10))
  run(taps, tap(1.3, 100, 100))      # the one before is too long ago
  assert [tap.start for tap in taps.burst(event(1.5))] == [1.3] and taps.burst(event(1.6)) == taps.burst(event(1.5, slot=1)) == []
  run(taps, tap(1.5, 100, 100))
  assert [tap.start for tap in taps.burst(event(1.7))] == [1.3, 1.5] and taps.burst(event(1.8)) == []


def method(path, name):
  tree = ast.parse((UI_DIR / path).read_text(encoding="utf-8"))
  return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


@pytest.fixture
def tici(monkeypatch):
  """The real touch handling of the C3 screen, its sidebar and its road view with the experimental mode button. Nothing is drawn."""
  clock, sent, buttons, clicked = NS(now=0.), [], [], []
  gui, ui = NS(mouse_events=[], show_touches=False), NS(started=True, new_ui_mode=0, sm=None, show_camera_with_cluster=False)
  ui.params = NS(get_bool=lambda name: False)
  monkeypatch.setattr(widgets, "gui_app", gui)
  monkeypatch.setattr(widgets, "device", NS(awake=True))
  settings, web = rl.Rectangle(50, 35, 200, 117), rl.Rectangle(60, 860, 180, 180)
  ns = {"time": NS(monotonic=lambda: clock.now), "ui_state": ui, "gui_app": gui, "rl": rl, "NEW_UI_WAYON": 1, "SIDEBAR_AUTO_HIDE_S": 10.,
        "MainState": NS(ONROAD=2, SETTINGS=1), "SIDEBAR_WIDTH": 300, "SETTINGS_BTN": settings, "HOME_BTN": web, "MousePos": MousePos,
        "messaging": NS(new_message=lambda name, valid: (name, valid))}

  def real(path, *names):
    body = [method(path, name) for name in names]
    found = dict(ns)
    exec(compile(ast.Module(body=body, type_ignores=[]), path, "exec"), found)
    return {name: found[name] for name in names}

  class Button(widgets.Widget):
    def _render(self, rect):
      pass

    def _handle_mouse_release(self, pos):
      buttons.append(clock.now)

  class Hud:
    button_at = real("onroad/hud_renderer.py", "button_at")["button_at"]

    def __init__(self):
      self._exp_button = Button()

  class Road(widgets.Widget):
    locals().update(real("onroad/augmented_road_view.py", "button_at", "_handle_mouse_press", "_handle_mouse_release"))
    set_cluster_hud_connected = prewarm_nui = lambda *_: None

    prepared = True      # NewUi 1: until then the Carrot screen stays

    def __init__(self):
      super().__init__()
      self._hud_renderer = Hud()

    def _render(self, rect):
      self._drawing_nui = ui.new_ui_mode == 1 and self.prepared
      if not self._drawing_nui:
        self._hud_renderer._exp_button.render(rl.Rectangle(rect.x + rect.width - 30 - 192, rect.y + 30, 192, 192))

  class Sidebar(widgets.Widget):
    locals().update(real("layouts/sidebar.py", "button_at", "_handle_mouse_release"))
    _recording_audio, _mic_indicator_rect = False, rl.Rectangle(170, 245, 75, 40)

    def __init__(self):
      super().__init__()
      self.set_visible(False)
      self._on_settings_click, self._on_carrot_web_click = lambda: clicked.append("settings"), lambda: clicked.append("web")

    def _render(self, rect):
      pass

  class Layout:
    locals().update(real("layouts/main.py", "_render", "_goes_on", "_handle_bookmark_taps", "_on_onroad_clicked", "_auto_hide_sidebar", "_render_main_content"))
    _handle_onroad_transition = _handle_carrot_record_cmd = lambda *_: None
    _setup_gate = NS(update=lambda blocked: None)
    _rect = rl.Rectangle(0, 0, 2160, 1080)
    _content_rect, _sidebar_rect = rl.Rectangle(300, 0, 1860, 1080), rl.Rectangle(0, 0, 300, 1080)
    _sidebar_hide_at, _sidebar_before, _current_mode, _road_pressed, _taps_go_on = None, (False, None), 2, False, False

    def __init__(self):
      self._sidebar, self._layouts = Sidebar(), {2: Road()}
      self._bookmark_taps, self._pm = TripleTap(2160), NS(send=lambda name, msg: sent.append((name, msg)))
      self._layouts[2].set_click_callback(self._on_onroad_clicked)
      self._sidebar.set_touch_valid_callback(lambda: not self._taps_go_on)     # as in _setup_callbacks

  layout = Layout()

  def frame(events):
    clock.now = events[-1].t + .02
    gui.mouse_events = events
    layout._render(None)

  def taps(*at, y=900.):
    for t, x in at:
      for ev in tap(t, x, y if x < 1900 else 145.):
        frame([ev])

  return NS(frame=frame, taps=taps, sidebar=layout._sidebar, clicked=clicked, layout=layout, sent=sent, ui=ui, buttons=buttons)


@pytest.mark.parametrize("x", [270., 1500.])
@pytest.mark.parametrize("before", [False, True])
def test_c3_sends_it_and_leaves_the_sidebar_as_it_was(tici, x, before):
  tici.sidebar.set_visible(before)
  for t in (1., 1.3, 1.6):
    for ev in tap(t, x, 900.):
      tici.frame([ev])
  assert tici.sent == [("bookmarkButton", ("bookmarkButton", True))]
  assert tici.sidebar.is_visible == before and not tici.clicked
  for ev in tap(1.9, x, 900.):     # a fourth
    tici.frame([ev])
  assert len(tici.sent) == 1 and tici.sidebar.is_visible == before and not tici.clicked


def test_c3_one_tap_opens_the_sidebar_at_once_and_its_buttons_work_after(tici):
  tici.frame([event(1., 1500., 900.)])
  assert tici.sidebar.is_visible
  tici.frame([event(1.08, 1500., 900., "release")])
  for ev in tap(2., 100., 900.):
    tici.frame([ev])
  assert tici.clicked == ["web"] and tici.sidebar.is_visible and not tici.sent


def test_c3_taps_on_a_button_of_the_open_sidebar_are_not_a_bookmark(tici):
  tici.sidebar.set_visible(True)
  tici.taps((1., 100.), (1.3, 100.), (1.6, 100.))
  assert not tici.sent and tici.clicked == ["web"] * 3 and tici.sidebar.is_visible


@pytest.mark.parametrize("before", [False, True])
@pytest.mark.parametrize("times", [(1., 1.67, 1.85), (1., 1.3, 1.95)])
def test_c3_the_left_side_takes_the_same_rhythm(tici, times, before):
  tici.sidebar.set_visible(before)
  tici.taps(*((t, 100.) for t in times), y=600.)
  assert len(tici.sent) == 1 and tici.sidebar.is_visible == before and not tici.clicked


def test_c3_three_where_the_sidebar_has_a_button(tici):
  tici.taps((1., 100.), (1.2, 100.), (1.4, 100.))        # too quick for a button that came up with the first
  assert len(tici.sent) == 1 and not tici.clicked and not tici.sidebar.is_visible
  tici.taps((3., 100.), (3.3, 100.))                     # else the button takes it
  assert len(tici.sent) == 1 and tici.clicked == ["web"]


def test_c3_settings_pressed_twice_beside_where_the_sidebar_was_opened(tici):
  tici.taps((1., 310.), (1.3, 230.), (1.6, 230.), y=100.)
  assert tici.clicked == ["settings"] * 2 and not tici.sent and tici.sidebar.is_visible


@pytest.mark.parametrize("gap", [.2, .24, .3])
def test_c3_the_menu_gets_what_is_not_on_the_same_button_from_the_first_tap(tici, gap):
  tici.taps((1., 310.), (1. + gap, 230.), (1. + 2 * gap, 230.), y=100.)           # opened beside the button
  assert tici.clicked == ["settings"] * 2 and not tici.sent and tici.sidebar.is_visible
  tici.sidebar.set_visible(False)
  tici.taps((5., 260.), (5. + gap, 240.), (5. + 2 * gap, 240.), y=100.)           # right beside it
  assert tici.clicked == ["settings"] * 4 and not tici.sent
  tici.sidebar.set_visible(False)
  tici.taps((9., 70.), (9. + gap, 140.), (9. + 2 * gap, 140.), y=100.)            # on it, but more than half of it away
  assert tici.clicked == ["settings"] * 6 and not tici.sent and tici.sidebar.is_visible


@pytest.mark.parametrize("gap", [.1, .2, .3])
@pytest.mark.parametrize("first", [100., 270.])       # on the button, and beside it
def test_c3_a_button_of_a_menu_that_was_open_is_never_a_tap(tici, gap, first):
  tici.sidebar.set_visible(True)
  tici.taps((1., first), (1. + gap, 100.), (1. + 2 * gap, 100.), y=100.)
  assert tici.clicked == ["settings"] * (3 if first == 100. else 2) and not tici.sent and tici.sidebar.is_visible


def test_c3_a_button_that_comes_up_in_the_open_menu_is_not_a_tap(tici):
  tici.sidebar.set_visible(True)
  tici.sidebar._open_settings_callback = lambda: tici.clicked.append("microphone")
  tici.taps((1., 200.), y=260.)
  tici.sidebar._recording_audio = True
  tici.taps((1.2, 200.), (1.4, 200.), y=260.)
  assert tici.clicked == ["microphone"] * 2 and not tici.sent and tici.sidebar.is_visible


def test_c3_a_menu_opened_there_long_ago_was_open_all_the_same(tici):
  tici.taps((1., 100.), y=100.)                               # opens it
  tici.taps((5., 1500.), y=900.)                              # closes it
  tici.taps((5.2, 100.), (5.4, 100.), y=100.)                 # opens it again: these three began with the open menu
  assert tici.clicked == ["settings"] and not tici.sent and tici.sidebar.is_visible


@pytest.mark.parametrize("second", [(.65, 270.), (.65, 1500.), (.2, 270.), (.2, 180.)])     # elsewhere, and too far from the third
def test_c3_a_tap_elsewhere_ends_it_and_the_button_wins(tici, second):
  t, x = second
  tici.taps((1., 130.), (1. + t, x), (1.2 + t, 130. if x != 180. else 80.), y=100.)
  if x == 1500.:                                              # on the road: that closed the menu, the third opened it again
    assert not tici.clicked and len(tici.sent) == 1
  else:
    assert tici.clicked == ["settings"] and not tici.sent and tici.sidebar.is_visible


def test_c3_a_finger_that_wanders_over_the_button_ends_it_too(tici):
  tici.taps((1., 80.), (1.2, 130.), (1.4, 180.), y=100.)     # each near the one before, the third not near the first
  assert tici.clicked == ["settings"] and not tici.sent and tici.sidebar.is_visible


@pytest.mark.parametrize("x", [150., 100.])
def test_c3_three_quick_ones_at_the_very_place_of_the_settings_button(tici, x):
  tici.taps((1., 130.), (1.2, x), (1.4, 130.), y=100.)
  assert len(tici.sent) == 1 and not tici.clicked and not tici.sidebar.is_visible


def test_c3_a_tap_on_the_experimental_mode_button_is_not_one_of_the_three(tici):
  tici.taps((1., 1500.), (1.3, 1500.), (1.6, 1990.))
  assert not tici.sent and len(tici.buttons) == 1 and not tici.sidebar.is_visible
  tici.taps((3., 1990.), (3.3, 1990.), (3.6, 1990.))
  assert not tici.sent and len(tici.buttons) == 4


@pytest.mark.parametrize("opened", [350., 1500.])
def test_c3_settings_right_after_opening_the_sidebar(tici, opened):
  tici.taps((1., opened), (1.3, 100.), y=100.)
  assert tici.clicked == ["settings"] and not tici.sent and tici.sidebar.is_visible


@pytest.mark.parametrize(("x", "taken"), [(1990., 1), (1500., 0)])
def test_c3_the_button_takes_a_tap_that_comes_in_one_frame(tici, x, taken):
  tici.taps((1., 1500.), (1.3, 1500.))
  tici.frame(tap(1.6, x, 145.))
  assert len(tici.buttons) == taken and len(tici.sent) == 1 - taken and not tici.sidebar.is_visible


def test_c3_all_of_it_in_one_slow_frame(tici):
  tici.frame(tap(1., 1500.) + tap(1.3, 1500.) + tap(1.6, 1990., 145.))
  assert len(tici.buttons) == 1 and not tici.sent
  tici.frame(tap(3., 1500.) + tap(3.3, 1500.) + tap(3.6, 1500.))
  assert len(tici.sent) == 1


@pytest.mark.parametrize("one_frame", [False, True])
def test_c3_the_button_still_there_while_the_new_ui_is_prepared(tici, one_frame):
  tici.ui.new_ui_mode, tici.layout._layouts[2].prepared = 1, False
  tici.taps((1., 1500.), (1.3, 1500.))
  tici.frame(tap(1.6, 1990., 145.)) if one_frame else tici.taps((1.6, 1990.))
  assert len(tici.buttons) == 1 and not tici.sent


def test_c3_the_corner_is_road_in_the_new_ui(tici):
  tici.ui.new_ui_mode = 1        # it has no button there
  tici.taps((1., 1990.), (1.3, 1990.), (1.6, 1990.))
  assert len(tici.sent) == 1 and not tici.buttons and not tici.sidebar.is_visible


def test_c3_the_sidebar_goes_back_to_before_the_three_not_before_an_earlier_tap(tici):
  tici.taps((1., 1500.), (1.63, 1500.), (2.1, 1500.), (2.3, 1500.))       # opens, closes, opens; the last three count
  assert len(tici.sent) == 1 and tici.sidebar.is_visible
  tici.taps((2.95, 1500.))                                                # a tap of its own again
  assert len(tici.sent) == 1 and not tici.sidebar.is_visible


def test_c3_not_while_parked(tici):
  tici.ui.started = False
  for t in (1., 1.3, 1.6):
    for ev in tap(t, 1500., 900.):
      tici.frame([ev])
  assert not tici.sent


def test_c4_road_view_and_plot_only():
  main, page, plot = object(), NS(is_visible=True, rect=NS(x=3.)), NS(is_visible=True, rect=NS(x=536.))
  ui, gui = NS(started=True), NS(active=main)
  gui.get_active_widget = lambda: gui.active
  layout = NS(_surface=NS(start_time=None), _shown_surface="onroad", _onroad_layout=page, _debug_layout=plot, _rect=NS(x=0., width=536.))
  ns = {"ui_state": ui, "gui_app": gui}
  exec(compile(ast.Module(body=[method("mici/layouts/main.py", "_road_shown")], type_ignores=[]), "main.py", "exec"), ns)
  gui.active = layout
  shown = lambda: ns["_road_shown"](layout)     # noqa: E731
  assert shown()
  page.rect.x = 200.                             # half swiped away
  assert not shown()
  page.rect.x = -30.                             # a wobbling finger moves the page a little
  assert shown()
  layout._shown_surface = "plot"                 # and pushed back to the road view by hand
  assert shown()
  page.rect.x, plot.rect.x = -536., 0.
  assert shown()
  gui.active = main                              # settings on top
  assert not shown()
  gui.active, ui.started = layout, False
  assert not shown()


@pytest.mark.parametrize("saved", [True, False, OSError])
def test_the_notice_comes_only_after_it_is_saved(saved):
  done = []

  class SubMaster:
    updated, logMonoTime, rounds = {"rawAudioData": False, "carState": False}, {"bookmarkButton": 12_500_000_000}, 0

    def __init__(self, names):
      pass

    def update(self):
      self.rounds += 1
      if self.rounds > 2:
        raise KeyboardInterrupt
      self.updated["bookmarkButton"] = self.rounds == 1

  def add(root, route, at):
    done.append(("add", root, route, at))
    if saved is OSError:
      raise OSError("no space left")
    return {} if saved else None

  quiet = NS(info=lambda *_: None, warning=lambda *_: None, exception=lambda *_: None)
  ns = {"time": NS(monotonic=lambda: 99.), "Params": lambda: NS(get=lambda name: "route"), "cloudlog": quiet, "bookmarks": NS(add=add),
        "Paths": NS(log_root=lambda: "logs"),
        "messaging": NS(PubMaster=lambda names: NS(send=lambda name, msg: done.append(name)), SubMaster=SubMaster, new_message=lambda name, valid: name)}
  exec(compile(ast.Module(body=[method("feedback/feedbackd.py", name) for name in ("remember", "main")], type_ignores=[]), "feedbackd.py", "exec"), ns)
  with pytest.raises(KeyboardInterrupt):
    ns["main"]()
  assert done == [("add", "logs", "route", 12.5)] + ["userBookmark"] * (saved is True)
