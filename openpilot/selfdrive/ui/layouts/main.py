import time
import pyray as rl
from enum import IntEnum
import openpilot.cereal.messaging as messaging
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.sidebar import Sidebar, SIDEBAR_WIDTH
from openpilot.selfdrive.ui.layouts.home import HomeLayout
from openpilot.selfdrive.ui.layouts.settings.settings import SettingsLayout, PanelType
from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
from openpilot.selfdrive.ui.carrot_param_cache import TimedSnapshotCache, read_screen_record
from openpilot.selfdrive.ui.triple_tap import TripleTap
from openpilot.selfdrive.ui.ui_state import device, ui_state, NEW_UI_WAYON
from openpilot.selfdrive.ui.widgets.carrot_web_dialog import CarrotWebDialog
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.layouts.onboarding import OnboardingWindow
from openpilot.selfdrive.ui.widgets.hlpilot_setup import HLPilotSetupGate, HLPilotSetupWindow


SIDEBAR_AUTO_HIDE_S = 10.0  # NewUi 1: a sidebar opened onroad closes itself after this long without a touch on it


class MainState(IntEnum):
  HOME = 0
  SETTINGS = 1
  ONROAD = 2


class MainLayout(Widget):
  def __init__(self):
    super().__init__()

    self._sidebar = Sidebar()
    self._current_mode = MainState.HOME
    self._prev_onroad = False

    # Initialize layouts
    self._layouts = {MainState.HOME: HomeLayout(), MainState.SETTINGS: SettingsLayout(), MainState.ONROAD: AugmentedRoadView()}

    self._sidebar_rect = rl.Rectangle(0, 0, 0, 0)
    self._sidebar_hide_at: float | None = None  # NewUi 1 onroad auto-hide deadline
    self._content_rect = rl.Rectangle(0, 0, 0, 0)

    # Three taps on the road view bookmark the moment. Each tap also opens or closes the sidebar at once, as ever: the
    # three leave it as it was before the first.
    self._pm = messaging.PubMaster(['bookmarkButton'])
    self._bookmark_taps = TripleTap(gui_app.width)
    self._road_pressed = False
    self._taps_go_on = False     # the presses of this frame only go on with the tap before
    self._sidebar_before: tuple[bool, float | None] = (False, None)

    # Set callbacks
    self._setup_callbacks()

    gui_app.push_widget(self)

    # Start onboarding if terms or training not completed, make sure to push after self
    self._onboarding_window = OnboardingWindow()
    if not self._onboarding_window.completed:
      gui_app.push_widget(self._onboarding_window)
    # First install: the Carrot Web QR stays up until the essential setup is done there (system/manager/hlpilot_setup.py)
    self._setup_gate = HLPilotSetupGate(HLPilotSetupWindow(on_open_wifi=self._open_wifi_from_setup), self)
    # carrot_man
    self._last_carrot_cmd_idx = -1
    self._screen_record_param = TimedSnapshotCache(
      gui_app.is_recording(),
      lambda: read_screen_record(ui_state.params),
    )

  def _sync_screen_record_state(self, requested: bool) -> bool:
    recording = gui_app.is_recording()
    if requested != recording:
      ui_state.params.put_bool_nonblocking("ScreenRecord", recording)
      self._screen_record_param.store_pending(recording, time.monotonic())
    return recording

  def _handle_carrot_record_cmd(self, sm) -> bool:
    screen_record = self._screen_record_param.refresh(time.monotonic())
    if screen_record and ui_state.started:
      gui_app.start_recording()
    else:
      gui_app.stop_recording()
    recording = self._sync_screen_record_state(screen_record)

    try:
      cm = sm['carrotMan']
      cmd_idx = int(cm.carrotCmdIndex)
      cmd = str(cm.carrotCmd)
      arg = str(cm.carrotArg)
    except Exception as e:
      print(f"Error reading carrotMan message: {e}")
      return recording

    if cmd_idx == self._last_carrot_cmd_idx or self._last_carrot_cmd_idx == -1:
      self._last_carrot_cmd_idx = cmd_idx
      return recording
    print(f"CarrotMan command received: {cmd} {arg} (index {cmd_idx})")
    self._last_carrot_cmd_idx = cmd_idx

    if not ui_state.started:
      return recording


    if cmd != "RECORD":
      return recording

    arg = arg.upper()
    if arg == "START":
      gui_app.start_recording()
    elif arg == "STOP":
      gui_app.stop_recording()
    elif arg == "TOGGLE":
      gui_app.toggle_recording()

    return self._sync_screen_record_state(screen_record)

  def _render(self, _):
    self._handle_onroad_transition()
    self._setup_gate.update(blocked=self._current_mode == MainState.SETTINGS)
    if ui_state.started:
      cluster_hud_connected = ui_state.params.get_bool("ClusterHudConnected")
      self._layouts[MainState.ONROAD].set_cluster_hud_connected(
        cluster_hud_connected,
        ui_state.show_camera_with_cluster,
      )
    elif ui_state.new_ui_mode == NEW_UI_WAYON:
      self._layouts[MainState.ONROAD].prewarm_nui()  # NewUi 1 picked offroad: ready before driving
    self._auto_hide_sidebar(time.monotonic())
    self._sidebar_before = (self._sidebar.is_visible, self._sidebar_hide_at)
    presses = [event for event in gui_app.mouse_events if event.left_pressed]
    self._taps_go_on = bool(presses) and all(self._goes_on(press) for press in presses)
    self._render_main_content()
    self._handle_bookmark_taps()
    self._handle_carrot_record_cmd(ui_state.sm)

  def _setup_callbacks(self):
    self._sidebar.set_callbacks(on_settings=self._on_settings_clicked,
                                on_carrot_web=lambda: gui_app.push_widget(CarrotWebDialog()),
                                open_settings=lambda: self.open_settings(PanelType.TOGGLES))
    self._layouts[MainState.HOME]._setup_widget.set_open_settings_callback(lambda: self.open_settings(PanelType.FIREHOSE))
    self._layouts[MainState.HOME].set_settings_callback(lambda: self.open_settings(PanelType.TOGGLES))
    self._layouts[MainState.SETTINGS].set_callbacks(on_close=self._set_mode_for_state)
    self._layouts[MainState.ONROAD].set_click_callback(self._on_onroad_clicked)
    # The sidebar that a tap has just opened must not take the next one at the same place for its buttons.
    self._sidebar.set_touch_valid_callback(lambda: not self._taps_go_on)
    device.add_interactive_timeout_callback(self._set_mode_for_state)

  def _update_layout_rects(self):
    self._sidebar_rect = rl.Rectangle(self._rect.x, self._rect.y, SIDEBAR_WIDTH, self._rect.height)

    x_offset = SIDEBAR_WIDTH if self._sidebar.is_visible else 0
    self._content_rect = rl.Rectangle(self._rect.y + x_offset, self._rect.y, self._rect.width - x_offset, self._rect.height)

  def _handle_onroad_transition(self):
    if ui_state.started != self._prev_onroad:
      self._prev_onroad = ui_state.started

      self._set_mode_for_state()

  def _set_mode_for_state(self):
    if ui_state.started:
      # Don't hide sidebar from interactive timeout
      if self._current_mode != MainState.ONROAD:
        self._sidebar.set_visible(False)
      self._set_current_layout(MainState.ONROAD)
    else:
      self._set_current_layout(MainState.HOME)
      self._sidebar.set_visible(True)

  def _set_current_layout(self, layout: MainState):
    if layout != self._current_mode:
      self._layouts[self._current_mode].hide_event()
      self._current_mode = layout
      self._layouts[self._current_mode].show_event()

  def open_settings(self, panel_type: PanelType):
    self._layouts[MainState.SETTINGS].set_current_panel(panel_type)
    self._set_current_layout(MainState.SETTINGS)
    self._sidebar.set_visible(False)

  def _open_wifi_from_setup(self):
    # The network panel is the Wi-Fi list. The setup screen comes back once the settings are closed.
    gui_app.pop_widget()
    self.open_settings(PanelType.NETWORK)

  def _on_settings_clicked(self):
    self.open_settings(PanelType.DEVICE)

  def _goes_on(self, press) -> bool:
    """A press on a button of the sidebar that only goes on with the tap that opened it: all of them at one place on that button.
    With any doubt the button gets it: a missed bookmark does less harm than one that nobody made."""
    taps, button = self._bookmark_taps.burst(press), self._sidebar.button_at(press.pos)
    if not taps or button is None or taps[0].before[0]:
      return False
    near = min(button.width, button.height) / 2
    return all(rl.check_collision_point_rec(tap.pos, button) and
               max(abs(press.pos.x - tap.pos.x), abs(press.pos.y - tap.pos.y)) < near for tap in taps)

  def _handle_bookmark_taps(self):
    pressed, self._road_pressed = self._road_pressed, False
    onroad = ui_state.started and self._current_mode == MainState.ONROAD
    sidebar_shown = self._sidebar_before[0]

    def on_road(event) -> bool:
      # Anywhere but on a button, which takes it for itself.
      if sidebar_shown and event.pos.x < SIDEBAR_WIDTH:
        return onroad and (self._taps_go_on or self._sidebar.button_at(event.pos) is None)
      return onroad and pressed and not self._layouts[MainState.ONROAD].button_at(event.pos)

    if self._bookmark_taps.update(gui_app.mouse_events, on_road, self._sidebar_before):
      self._pm.send('bookmarkButton', messaging.new_message('bookmarkButton', valid=True))
      visible, self._sidebar_hide_at = self._bookmark_taps.before
      self._sidebar.set_visible(visible)

  def _on_onroad_clicked(self):
    self._road_pressed = True
    if any(event.left_pressed and self._bookmark_taps.extra(event.t) for event in gui_app.mouse_events):
      return
    self._sidebar.set_visible(not self._sidebar.is_visible)
    self._sidebar_hide_at = (time.monotonic() + SIDEBAR_AUTO_HIDE_S
                             if self._sidebar.is_visible and ui_state.new_ui_mode == NEW_UI_WAYON else None)

  def _auto_hide_sidebar(self, now: float) -> None:
    """NewUi 1: close the onroad sidebar 10 s after it was opened or last touched; a tap opens it again."""
    if not (ui_state.started and self._current_mode == MainState.ONROAD and self._sidebar.is_visible and
            ui_state.new_ui_mode == NEW_UI_WAYON):
      self._sidebar_hide_at = None
      return
    if self._sidebar_hide_at is None:  # opened under another NewUi value before switching to 1
      self._sidebar_hide_at = now + SIDEBAR_AUTO_HIDE_S
    if any(event.pos.x < self._sidebar_rect.x + self._sidebar_rect.width for event in gui_app.mouse_events):
      self._sidebar_hide_at = now + SIDEBAR_AUTO_HIDE_S  # still using it
    elif now >= self._sidebar_hide_at:
      self._sidebar.set_visible(False)
      self._sidebar_hide_at = None

  def _render_main_content(self):
    # Render sidebar
    if self._sidebar.is_visible:
      self._sidebar.render(self._sidebar_rect)

    content_rect = self._content_rect if self._sidebar.is_visible else self._rect
    self._layouts[self._current_mode].render(content_rect)
