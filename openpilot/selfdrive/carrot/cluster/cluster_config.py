from __future__ import annotations

import time

KST_OFFSET_SECONDS = 9 * 60 * 60
from dataclasses import dataclass

DESIGN_WIDTH = 1920
DESIGN_HEIGHT = 480

Color3 = tuple[int, int, int]
Color4 = tuple[int, int, int, int]


@dataclass(frozen=True, slots=True)
class ClusterTheme:
    name: str
    is_dark: bool
    bg: Color3
    panel_bg: Color3
    text: Color3
    muted: Color3
    faint: Color3
    road: Color3
    road_edge: Color3
    lane_marking_border: Color4
    road_edge_backing: Color4
    path_shadow: Color4
    path_uncertainty: Color4
    path_body: Color4
    path_highlight: Color4
    world_label_shadow: Color3
    world_label_text: Color3
    clock_bg: Color4
    clock_outline: Color4
    clock_text: Color3
    gauge_bg: Color3
    gauge_midline: Color3
    inactive_signal_fill: Color4
    inactive_signal_outline: Color3
    route_panel_bg: Color3
    route_video_bg: Color3
    route_video_status: Color3
    primary_vehicle: Color3
    model_vehicle: Color3
    default_vehicle: Color3


CLUSTER_THEME_AUTO = 0
CLUSTER_THEME_DARK = 1
CLUSTER_THEME_LIGHT = 2
CLUSTER_ENCODER_AUTO = 0
CLUSTER_ENCODER_JPEG = 1
CLUSTER_ENCODER_HARDWARE = 2
CLUSTER_ENCODER_SOFTWARE = 3
CLUSTER_HUD_PARAM = "ClusterHud"
CLUSTER_HUD_DEBUG_PARAM = "ClusterHudDebug"
CLUSTER_BRIGHTNESS_PARAM = "ClusterHudBrightness"
CLUSTER_ORIENTATION_PARAM = "ClusterHudOrientation"
CLUSTER_ENCODER_PARAM = "ClusterHudEncoder"
CLUSTER_HUD_MIRROR_PARAM = "ClusterHudMirror"
CLUSTER_THEME_PARAM = "ClusterHudTheme"
CLUSTER_RADAR_INFO_PARAM = "ClusterHudRadarInfo"
CLUSTER_RADAR_DISPLAY_PARAM = "ClusterHudRadarDisplay"
CLUSTER_RADAR_SOURCE_COLOR_PARAM = "ClusterHudRadarSourceColor"
CLUSTER_CAMERA_VIEW_MODE_DEFAULT = 0
CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM = 1
CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA = 2
CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA = 3
CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA = 4
CLUSTER_CAMERA_VIEW_MODE_PARAM = "ClusterHudCameraViewMode"
CLUSTER_ROAD_CAMERA_AUTO_WIDE_MAX_KPH = 36.0
CLUSTER_ROAD_CAMERA_AUTO_NARROW_MIN_KPH = 54.0
CLUSTER_WIDE_CAMERA_ZOOM_MIN = 1.0
CLUSTER_WIDE_CAMERA_ZOOM_MAX = 1.55
CLUSTER_PANEL_LAYOUT_DRIVING_LEFT = 0
CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT = 1
CLUSTER_PANEL_LAYOUT_PARAM = "ClusterHudPanelLayout"
CLUSTER_SCREEN_MODE_FULLSCREEN_3D = -1
CLUSTER_SCREEN_MODE_DEFAULT = 0
CLUSTER_SCREEN_MODE_DEBUG = 1
CLUSTER_SCREEN_MODE_DEBUG_SYSTEM = 2
CLUSTER_SCREEN_MODE_DEBUG_GRAPH = 3
CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT = 4
CLUSTER_SCREEN_MODE_TRIP_REPORT = 5
CLUSTER_SCREEN_MODE_NAVI = 6
CLUSTER_SCREEN_MODE_NAV_MODEL = 7
CLUSTER_SCREEN_MODE_LAYOUT2_MAP = 8  # 3-panel + nav map
CLUSTER_SCREEN_MODE_LAYOUT2 = 9  # 3-panel without the nav map (the old display mode 2)
CLUSTER_SCREEN_MODE_LAYOUT3 = 10  # Hyuk's Navdy-style layout 3 (cluster_layout3.py): speed left, road scene centre, music right
CLUSTER_SCREEN_MODE_PARAM = "ClusterHudDisplayMode"
# Display mode is the only layout selector; its values are the former screen-mode
# values (-1..10, 10 = layout 3). The 3-panel screens (8, 9) draw the
# cluster_layout2.py rendering; every other mode draws the current layout.
CLUSTER_LEGACY_SCREEN_MODE_PARAM = "ClusterHudScreenMode"
CLUSTER_DISPLAY_UNIFIED_PARAM = "ClusterHudDisplayUnified"
CLUSTER_LAYOUT_CURRENT = 1
CLUSTER_LAYOUT_3PANEL = 2
CLUSTER_LAYOUT_3PANEL_MAP = 3  # 3-panel with the Carrot Navi map in its card while navigating
CLUSTER_LAYOUT_LAYOUT3 = 4  # layout 3 (screen mode 10)
# Pre-unification ClusterHudDisplayMode values (0 off, 1 current, 2 3-panel, 3 3-panel+map,
# 4-6 empty shells = current), read once at startup to migrate old devices into the
# unified display mode (apply_display_mode_unification).
CLUSTER_LEGACY_DISPLAY_MODE_OFF = 0
CLUSTER_LEGACY_DISPLAY_MODE_CURRENT = 1
CLUSTER_LEGACY_DISPLAY_MODE_3PANEL = 2
CLUSTER_LEGACY_DISPLAY_MODE_3PANEL_MAP = 3
CLUSTER_LEGACY_DISPLAY_MODE_MAX = 6
# ClusterHudVehicleSlot1..4: what each cell of layout 2's vehicle card shows (cluster_layout2.vehicle_card_cells).
# The numbers are the carrot web options; all four at AUTO keep the card as the car reports it.
CLUSTER_VEHICLE_SLOT_PARAMS = tuple(f"ClusterHudVehicleSlot{n}" for n in range(1, 5))
VEHICLE_SLOT_AUTO = 0
VEHICLE_SLOT_EMPTY = 1
VEHICLE_SLOT_BATTERY = 2
VEHICLE_SLOT_COOLANT = 3
VEHICLE_SLOT_INTAKE = 4
VEHICLE_SLOT_GENERATOR = 5
VEHICLE_SLOT_FUEL = 6
VEHICLE_SLOT_OIL_LIFE = 7
VEHICLE_SLOT_OUTSIDE = 8
VEHICLE_SLOT_RPM = 9
VEHICLE_SLOT_TOP_SPEED = 10
VEHICLE_SLOT_HARD_ACCEL = 11
VEHICLE_SLOT_HARD_BRAKE = 12
VEHICLE_SLOT_MAX = VEHICLE_SLOT_HARD_BRAKE
VEHICLE_SLOTS_AUTO = (VEHICLE_SLOT_AUTO,) * len(CLUSTER_VEHICLE_SLOT_PARAMS)


def normalize_vehicle_slot(value: object) -> int:
    """One ClusterHudVehicleSlot value as an int 0-12; anything else (missing, unreadable, out of range) is AUTO."""
    if isinstance(value, bytes):
        value = value.decode("utf-8", "ignore")
    if isinstance(value, bool):
        return VEHICLE_SLOT_AUTO
    try:
        slot = int(value.strip()) if isinstance(value, str) else int(value)
    except (TypeError, ValueError):
        return VEHICLE_SLOT_AUTO
    return slot if VEHICLE_SLOT_AUTO <= slot <= VEHICLE_SLOT_MAX else VEHICLE_SLOT_AUTO


def normalize_legacy_display_mode(value: object) -> int:
    """Retired ClusterHudDisplayMode as an int 0-6; anything else (missing, unreadable, out of range) is 1."""
    if isinstance(value, bytes):
        value = value.decode("utf-8", "ignore")
    if isinstance(value, bool):
        return CLUSTER_LEGACY_DISPLAY_MODE_CURRENT
    try:
        mode = int(value.strip()) if isinstance(value, str) else int(value)
    except (TypeError, ValueError):
        return CLUSTER_LEGACY_DISPLAY_MODE_CURRENT
    if CLUSTER_LEGACY_DISPLAY_MODE_OFF <= mode <= CLUSTER_LEGACY_DISPLAY_MODE_MAX:
        return mode
    return CLUSTER_LEGACY_DISPLAY_MODE_CURRENT


def cluster_screen_layout(screen_mode: object) -> int:
    """The layout a screen mode draws: 9 the 3-panel, 8 the 3-panel with map, everything else current."""
    mode = normalize_cluster_screen_mode(screen_mode)
    if mode == CLUSTER_SCREEN_MODE_LAYOUT2:
        return CLUSTER_LAYOUT_3PANEL
    if mode == CLUSTER_SCREEN_MODE_LAYOUT2_MAP:
        return CLUSTER_LAYOUT_3PANEL_MAP
    if mode == CLUSTER_SCREEN_MODE_LAYOUT3:
        return CLUSTER_LAYOUT_LAYOUT3
    return CLUSTER_LAYOUT_CURRENT


def migrate_legacy_display_mode(screen_mode: object, display_mode: object) -> tuple[int, bool, bool]:
    """Translate an old (screen mode, display mode) pair to the single-switch equivalent.

    Returns (new_screen_mode, hud_off, needs_migration). Old precedence: display 0 kept the
    panel dark; display 2/3 (3-panel) beat every screen mode except the debug screens 1-4;
    screen 8 forced the map variant; display 1 and the 4-6 shells drew the current layout.
    needs_migration is False when the legacy value already means "current layout" (1, missing,
    unreadable), so a migrated device (legacy reset to 1) never migrates again.
    """
    screen = normalize_cluster_screen_mode(screen_mode)
    display = normalize_legacy_display_mode(display_mode)
    if display == CLUSTER_LEGACY_DISPLAY_MODE_CURRENT:
        return screen, False, False
    if display == CLUSTER_LEGACY_DISPLAY_MODE_OFF:
        return screen, True, True
    debug_screens = (
        CLUSTER_SCREEN_MODE_DEBUG,
        CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
        CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
        CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
    )
    if display == CLUSTER_LEGACY_DISPLAY_MODE_3PANEL:
        if screen in debug_screens or screen == CLUSTER_SCREEN_MODE_LAYOUT2_MAP:
            return screen, False, True
        return CLUSTER_SCREEN_MODE_LAYOUT2, False, True
    if display == CLUSTER_LEGACY_DISPLAY_MODE_3PANEL_MAP:
        if screen in debug_screens:
            return screen, False, True
        return CLUSTER_SCREEN_MODE_LAYOUT2_MAP, False, True
    # 4-6 were empty shells drawing the current layout; just consume the value.
    return screen, False, True


def apply_display_mode_unification(params) -> bool:
    """One-time migration into the unified ClusterHudDisplayMode (-1..10).

    The current screen mode is the truth on devices that already ran the
    screen-mode selector; a pre-unification display value (0 off, 2/3 3-panel,
    4-6 shells) is folded in with the old precedence. Writes the unified value
    (and ClusterHud=0 when the old value meant off), then sets the unified
    marker so a later manual change is never overwritten. Returns True when a
    migration was applied. Any params problem leaves everything untouched.
    """
    if params is None:
        return False
    try:
        if params.get(CLUSTER_DISPLAY_UNIFIED_PARAM) in (1, "1", b"1", True):
            return False
        screen_mode = normalize_cluster_screen_mode(params.get(CLUSTER_LEGACY_SCREEN_MODE_PARAM))
        new_mode, hud_off, _ = migrate_legacy_display_mode(
            screen_mode, params.get(CLUSTER_SCREEN_MODE_PARAM)
        )
        params.put_int(CLUSTER_SCREEN_MODE_PARAM, new_mode)
        if hud_off:
            params.put_int(CLUSTER_HUD_PARAM, 0)
        params.put_int(CLUSTER_DISPLAY_UNIFIED_PARAM, 1)
        return True
    except Exception:
        return False

CLUSTER_RADAR_INFO_NONE = 0
CLUSTER_RADAR_INFO_VEHICLE_SPEED = 1
CLUSTER_RADAR_INFO_VEHICLE_SPEED_DISTANCE = 2
CLUSTER_RADAR_INFO_ALL_SPEED = 3
CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE = 4
CLUSTER_RADAR_DISPLAY_MERGED = 0
CLUSTER_RADAR_DISPLAY_DETAIL = 1
CLUSTER_RADAR_SOURCE_COLOR_DEFAULT = 0
CLUSTER_RADAR_SOURCE_COLOR_BY_SOURCE = 1
SHOW_PLOT_MODE_PARAM = "ShowPlotMode"
AUTO_DARK_START_HOUR = 18
AUTO_LIGHT_START_HOUR = 6
H264_AUTO_BITRATE_REFERENCE_FPS = 30
H264_AUTO_BITRATE_REFERENCE_BPS = 7_000_000
H264_AUTO_BITRATE_MIN_BPS = 1_000_000
H264_AUTO_BITRATE_MAX_BPS = 14_000_000
H264_AUTO_BITRATE_GRANULARITY_BPS = 1_000

LIGHT_CLUSTER_THEME = ClusterTheme(
    name="light",
    is_dark=False,
    bg=(244, 246, 248),
    panel_bg=(250, 251, 252),
    text=(20, 24, 28),
    muted=(104, 112, 120),
    faint=(214, 220, 226),
    road=(218, 222, 226),
    road_edge=(108, 122, 138),
    lane_marking_border=(54, 62, 70, 205),
    road_edge_backing=(72, 82, 92, 118),
    path_shadow=(56, 72, 88, 70),
    path_uncertainty=(112, 169, 255, 74),
    path_body=(34, 126, 255, 220),
    path_highlight=(222, 239, 255, 238),
    world_label_shadow=(245, 248, 252),
    world_label_text=(8, 10, 12),
    clock_bg=(8, 10, 12, 150),
    clock_outline=(255, 255, 255, 72),
    clock_text=(255, 255, 255),
    gauge_bg=(232, 236, 240),
    gauge_midline=(88, 96, 104),
    inactive_signal_fill=(195, 202, 209, 92),
    inactive_signal_outline=(168, 176, 184),
    route_panel_bg=(248, 250, 252),
    route_video_bg=(18, 20, 22),
    route_video_status=(212, 218, 224),
    primary_vehicle=(50, 66, 82),
    model_vehicle=(88, 100, 112),
    default_vehicle=(70, 78, 88),
)

DARK_CLUSTER_THEME = ClusterTheme(
    name="dark",
    is_dark=True,
    # Match the map and disconnected backings on wide external displays.
    bg=(0, 0, 0),
    panel_bg=(18, 23, 29),
    text=(238, 242, 247),
    muted=(150, 160, 172),
    faint=(66, 76, 88),
    road=(30, 36, 43),
    road_edge=(118, 138, 158),
    lane_marking_border=(3, 6, 10, 205),
    road_edge_backing=(4, 8, 12, 196),
    path_shadow=(0, 0, 0, 110),
    path_uncertainty=(92, 154, 255, 82),
    path_body=(48, 146, 255, 230),
    path_highlight=(220, 238, 255, 245),
    world_label_shadow=(0, 0, 0),
    world_label_text=(238, 242, 247),
    clock_bg=(0, 0, 0, 172),
    clock_outline=(238, 242, 247, 72),
    clock_text=(255, 255, 255),
    gauge_bg=(18, 23, 29),
    gauge_midline=(98, 112, 128),
    inactive_signal_fill=(74, 86, 100, 92),
    inactive_signal_outline=(94, 108, 124),
    route_panel_bg=(16, 20, 25),
    route_video_bg=(5, 8, 12),
    route_video_status=(184, 194, 206),
    primary_vehicle=(92, 112, 134),
    model_vehicle=(108, 122, 138),
    default_vehicle=(84, 96, 110),
)


def normalize_cluster_theme_mode(value: object) -> str:
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("auto", "dark", "light"):
            return normalized
        try:
            value = int(normalized)
        except ValueError:
            return "auto"
    if value == CLUSTER_THEME_DARK:
        return "dark"
    if value == CLUSTER_THEME_LIGHT:
        return "light"
    return "auto"


def resolved_usb_h264_bitrate(requested_bitrate: str, target_fps: float, h264_fps: int) -> str:
    text = requested_bitrate.strip()
    if text.lower() != "auto":
        return text
    source_fps = int(max(1, round(target_fps if target_fps > 0 else float(h264_fps))))
    denominator = H264_AUTO_BITRATE_REFERENCE_FPS * H264_AUTO_BITRATE_GRANULARITY_BPS
    bitrate_bps = (
        (source_fps * H264_AUTO_BITRATE_REFERENCE_BPS + denominator // 2)
        // denominator
        * H264_AUTO_BITRATE_GRANULARITY_BPS
    )
    bitrate_bps = int(max(H264_AUTO_BITRATE_MIN_BPS, min(H264_AUTO_BITRATE_MAX_BPS, bitrate_bps)))
    if bitrate_bps % 1_000_000 == 0:
        return f"{bitrate_bps // 1_000_000}M"
    if bitrate_bps % 1_000 == 0:
        return f"{bitrate_bps // 1_000}k"
    return str(bitrate_bps)


def normalize_cluster_encoder_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "auto": CLUSTER_ENCODER_AUTO,
            "jpeg": CLUSTER_ENCODER_JPEG,
            "jpg": CLUSTER_ENCODER_JPEG,
            "hardware": CLUSTER_ENCODER_HARDWARE,
            "hw": CLUSTER_ENCODER_HARDWARE,
            "h264": CLUSTER_ENCODER_HARDWARE,
            "native": CLUSTER_ENCODER_HARDWARE,
            "software": CLUSTER_ENCODER_SOFTWARE,
            "sw": CLUSTER_ENCODER_SOFTWARE,
            "ffmpeg": CLUSTER_ENCODER_SOFTWARE,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_ENCODER_AUTO
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_ENCODER_AUTO
    if mode in (
        CLUSTER_ENCODER_AUTO,
        CLUSTER_ENCODER_JPEG,
        CLUSTER_ENCODER_HARDWARE,
        CLUSTER_ENCODER_SOFTWARE,
    ):
        return mode
    return CLUSTER_ENCODER_AUTO


def normalize_cluster_camera_view_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "default": CLUSTER_CAMERA_VIEW_MODE_DEFAULT,
            "mode0": CLUSTER_CAMERA_VIEW_MODE_DEFAULT,
            "mode-0": CLUSTER_CAMERA_VIEW_MODE_DEFAULT,
            "rear": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "bottom": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "ego-bottom": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "ego_bottom": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "mode1": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "mode-1": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "legacy": CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM,
            "camera": CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
            "road-camera": CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
            "road_camera": CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
            "mode2": CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
            "mode-2": CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
            "wide-camera": CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
            "wide_camera": CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
            "wide": CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
            "mode3": CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
            "mode-3": CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
            "auto-camera": CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
            "auto_camera": CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
            "camera-auto": CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
            "mode4": CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
            "mode-4": CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_CAMERA_VIEW_MODE_DEFAULT
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_CAMERA_VIEW_MODE_DEFAULT
    if mode == CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM:
        return CLUSTER_CAMERA_VIEW_MODE_EGO_BOTTOM
    if mode == CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA:
        return CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA
    if mode == CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA:
        return CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA
    if mode == CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA:
        return CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA
    return CLUSTER_CAMERA_VIEW_MODE_DEFAULT


def cluster_camera_view_is_road_camera(mode: object) -> bool:
    normalized = normalize_cluster_camera_view_mode(mode)
    return normalized in (
        CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
        CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
        CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
    )


def cluster_camera_view_prefers_wide(mode: object, speed_kph: float, currently_wide: bool) -> bool:
    normalized = normalize_cluster_camera_view_mode(mode)
    if normalized == CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA:
        return True
    if normalized != CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA:
        return False
    if currently_wide:
        return speed_kph < CLUSTER_ROAD_CAMERA_AUTO_NARROW_MIN_KPH
    return speed_kph <= CLUSTER_ROAD_CAMERA_AUTO_WIDE_MAX_KPH


def cluster_wide_camera_zoom_factor(speed_kph: float) -> float:
    ratio = max(0.0, min(1.0, speed_kph / CLUSTER_ROAD_CAMERA_AUTO_NARROW_MIN_KPH))
    smooth = ratio * ratio * (3.0 - 2.0 * ratio)
    return CLUSTER_WIDE_CAMERA_ZOOM_MIN + smooth * (
        CLUSTER_WIDE_CAMERA_ZOOM_MAX - CLUSTER_WIDE_CAMERA_ZOOM_MIN
    )


def normalize_cluster_panel_layout(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "default": CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
            "driving-left": CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
            "driving_left": CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
            "camera-left": CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
            "camera_left": CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
            "swapped": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
            "swap": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
            "driving-right": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
            "driving_right": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
            "camera-right": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
            "camera_right": CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
    try:
        layout = int(value)
    except (TypeError, ValueError):
        return CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
    if layout == CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT:
        return CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
    return CLUSTER_PANEL_LAYOUT_DRIVING_LEFT


def normalize_cluster_brightness_percent(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip()
        try:
            value = int(normalized)
        except ValueError:
            return 0
    try:
        brightness = int(value)
    except (TypeError, ValueError):
        return 0
    return min(100, max(0, brightness))


def normalize_cluster_screen_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "3d-fullscreen": CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
            "3d_fullscreen": CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
            "fullscreen-3d": CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
            "fullscreen_3d": CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
            "default": CLUSTER_SCREEN_MODE_DEFAULT,
            "debug": CLUSTER_SCREEN_MODE_DEBUG,
            "system": CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
            "debug-system": CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
            "debug_system": CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
            "graph": CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            "graph-full": CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            "graph_full": CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            "graph-right": CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
            "graph_right": CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
            "debug-graph": CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            "debug_graph": CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            "debug-graph-right": CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
            "debug_graph_right": CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
            "trip-report": CLUSTER_SCREEN_MODE_TRIP_REPORT,
            "trip_report": CLUSTER_SCREEN_MODE_TRIP_REPORT,
            "report": CLUSTER_SCREEN_MODE_TRIP_REPORT,
            "driving-report": CLUSTER_SCREEN_MODE_TRIP_REPORT,
            "driving_report": CLUSTER_SCREEN_MODE_TRIP_REPORT,
            "navi": CLUSTER_SCREEN_MODE_NAVI,
            "navigation": CLUSTER_SCREEN_MODE_NAVI,
            "nav-model": CLUSTER_SCREEN_MODE_NAV_MODEL,
            "layout2-map": CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
            "layout2_map": CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
            "layout-2-map": CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
            "layout_2_map": CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
            "layout2": CLUSTER_SCREEN_MODE_LAYOUT2,
            "3panel": CLUSTER_SCREEN_MODE_LAYOUT2,
            "3-panel": CLUSTER_SCREEN_MODE_LAYOUT2,
            "3_panel": CLUSTER_SCREEN_MODE_LAYOUT2,
            "layout3": CLUSTER_SCREEN_MODE_LAYOUT3,
            "layout-3": CLUSTER_SCREEN_MODE_LAYOUT3,
            "layout_3": CLUSTER_SCREEN_MODE_LAYOUT3,
            "navdy": CLUSTER_SCREEN_MODE_LAYOUT3,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_SCREEN_MODE_DEFAULT
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_SCREEN_MODE_DEFAULT
    if mode in (
        CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
        CLUSTER_SCREEN_MODE_DEFAULT,
        CLUSTER_SCREEN_MODE_DEBUG,
        CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
        CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
        CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
        CLUSTER_SCREEN_MODE_TRIP_REPORT,
        CLUSTER_SCREEN_MODE_NAVI,
        CLUSTER_SCREEN_MODE_NAV_MODEL,
        CLUSTER_SCREEN_MODE_LAYOUT2_MAP,
        CLUSTER_SCREEN_MODE_LAYOUT2,
        CLUSTER_SCREEN_MODE_LAYOUT3,
    ):
        return mode
    return CLUSTER_SCREEN_MODE_DEFAULT


def normalize_cluster_radar_info_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "none": CLUSTER_RADAR_INFO_NONE,
            "off": CLUSTER_RADAR_INFO_NONE,
            "vehicle-speed": CLUSTER_RADAR_INFO_VEHICLE_SPEED,
            "vehicle_speed": CLUSTER_RADAR_INFO_VEHICLE_SPEED,
            "vehicle-speed-distance": CLUSTER_RADAR_INFO_VEHICLE_SPEED_DISTANCE,
            "vehicle_speed_distance": CLUSTER_RADAR_INFO_VEHICLE_SPEED_DISTANCE,
            "all-speed": CLUSTER_RADAR_INFO_ALL_SPEED,
            "all_speed": CLUSTER_RADAR_INFO_ALL_SPEED,
            "all-speed-distance": CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE,
            "all_speed_distance": CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE
    if CLUSTER_RADAR_INFO_NONE <= mode <= CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE:
        return mode
    return CLUSTER_RADAR_INFO_ALL_SPEED_DISTANCE


def normalize_cluster_radar_display_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "default": CLUSTER_RADAR_DISPLAY_MERGED,
            "merge": CLUSTER_RADAR_DISPLAY_MERGED,
            "merged": CLUSTER_RADAR_DISPLAY_MERGED,
            "detail": CLUSTER_RADAR_DISPLAY_DETAIL,
            "detailed": CLUSTER_RADAR_DISPLAY_DETAIL,
            "raw": CLUSTER_RADAR_DISPLAY_DETAIL,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_RADAR_DISPLAY_MERGED
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_RADAR_DISPLAY_MERGED
    if mode == CLUSTER_RADAR_DISPLAY_DETAIL:
        return CLUSTER_RADAR_DISPLAY_DETAIL
    return CLUSTER_RADAR_DISPLAY_MERGED


def normalize_cluster_radar_source_color_mode(value: object) -> int:
    if isinstance(value, str):
        normalized = value.strip().lower()
        aliases = {
            "default": CLUSTER_RADAR_SOURCE_COLOR_DEFAULT,
            "off": CLUSTER_RADAR_SOURCE_COLOR_DEFAULT,
            "source": CLUSTER_RADAR_SOURCE_COLOR_BY_SOURCE,
            "on": CLUSTER_RADAR_SOURCE_COLOR_BY_SOURCE,
        }
        if normalized in aliases:
            return aliases[normalized]
        try:
            value = int(normalized)
        except ValueError:
            return CLUSTER_RADAR_SOURCE_COLOR_DEFAULT
    try:
        mode = int(value)
    except (TypeError, ValueError):
        return CLUSTER_RADAR_SOURCE_COLOR_DEFAULT
    if mode == CLUSTER_RADAR_SOURCE_COLOR_BY_SOURCE:
        return CLUSTER_RADAR_SOURCE_COLOR_BY_SOURCE
    return CLUSTER_RADAR_SOURCE_COLOR_DEFAULT



def kst_time_tuple(now: float | None = None) -> time.struct_time:
    timestamp = time.time() if now is None else float(now)
    return time.gmtime(timestamp + KST_OFFSET_SECONDS)


def kst_clock_text_12h(*, include_seconds: bool = False, now: float | None = None) -> str:
    local_time = kst_time_tuple(now)
    hour = local_time.tm_hour % 12 or 12
    seconds = f":{local_time.tm_sec:02d}" if include_seconds else ""
    return f"{hour}:{local_time.tm_min:02d}{seconds}"


def current_cluster_theme(mode: object = "auto", now: float | None = None) -> ClusterTheme:
    normalized = normalize_cluster_theme_mode(mode)
    if normalized == "dark":
        return DARK_CLUSTER_THEME
    if normalized == "light":
        return LIGHT_CLUSTER_THEME

    local_hour = time.localtime(now).tm_hour if now is not None else time.localtime().tm_hour
    if local_hour >= AUTO_DARK_START_HOUR or local_hour < AUTO_LIGHT_START_HOUR:
        return DARK_CLUSTER_THEME
    return LIGHT_CLUSTER_THEME


BG = LIGHT_CLUSTER_THEME.bg
PANEL_BG = LIGHT_CLUSTER_THEME.panel_bg
TEXT = LIGHT_CLUSTER_THEME.text
MUTED = LIGHT_CLUSTER_THEME.muted
FAINT = LIGHT_CLUSTER_THEME.faint
ROAD = LIGHT_CLUSTER_THEME.road
ROAD_EDGE = LIGHT_CLUSTER_THEME.road_edge
WHITE = (255, 255, 255)
BLUE = (38, 132, 255)
BLUE_SOFT = (168, 207, 255)
SKY_BLUE = (135, 206, 235)  # Web skyblue; Bluetooth connected icon (2026-11-19).
YELLOW = (218, 202, 37)
GREEN = (20, 188, 104)
AMBER = (244, 172, 54)
RED = (222, 72, 64)
PURPLE = (156, 92, 255)
VEHICLE_NAVI = (199, 125, 255)
EGO = (32, 89, 179)
CAR_DARK = LIGHT_CLUSTER_THEME.default_vehicle

MAX_SPEED_KPH = 260.0
MAX_ACCEL_MPS2 = 5.0
CONTROLLER_ACCEL_MPS2 = 3.2
CONTROLLER_BRAKE_MPS2 = 5.0
COAST_DECEL_MPS2 = 0.18
DRAG_DECEL_PER_MPS = 0.012
LANE_CHANGE_SECONDS = 4.2
LANE_CHANGE_MIN_SECONDS = 2.2
LANE_CHANGE_MAX_SECONDS = 4.8
LANE_RECENTER_SECONDS = 1.35
MODEL_DIRECT_LANE_RECENTER_SECONDS = 0.85
DEFAULT_LANE_WIDTH_M = 3.6
MAX_STEERING_ANGLE_DEG = 45.0
TURN_SIGNAL_SECONDS = 5.4
TURN_SIGNAL_BLINK_PERIOD_SECONDS = 1.0
TURN_SIGNAL_BLINK_ON_SECONDS = TURN_SIGNAL_BLINK_PERIOD_SECONDS * 0.5

CAMERA_CENTER_X = 1050.0
CAMERA_HORIZON_Y = 30.0
CAMERA_HEIGHT_M = 1.45
CAMERA_FOCAL_X = 240.0
CAMERA_FOCAL_Y = 1050.0
ROAD_NEAR_M = 0.75
ROAD_FAR_M = 90.0
ROAD_CURVE_M_PER_M2 = 0.0042
EGO_FORWARD_M = 4.18
PATH_START_M = EGO_FORWARD_M
PATH_END_M = 72.0
PATH_HEIGHT_M = 0.10
PATH_LANE_CHANGE_CURVE_START_M = 6.70
PATH_LANE_CHANGE_CURVE_END_M = 15.50
SURROUND_MAX_YAW_DEG = 180.0
SURROUND_MAX_PITCH_DEG = 18.0
SURROUND_VIEW_SMOOTH_SECONDS = 0.16
SURROUND_CAMERA_DISTANCE_M = 6.3
SURROUND_CAMERA_HEIGHT_M = 2.65
SURROUND_TARGET_FORWARD_M = 7.6
SURROUND_TARGET_HEIGHT_M = 0.25
SURROUND_CENTER_Y = 265.0
SURROUND_FOCAL_X = 315.0
SURROUND_FOCAL_Y = 355.0
SURROUND_ROAD_REAR_M = -70.0
SURROUND_ROAD_FRONT_M = 115.0
SURROUND_ROAD_STEPS = 96
SURROUND_ROAD_NEAR_DEPTH_M = 0.75
VEHICLE_WIDTH_M = 1.82
VEHICLE_LENGTH_M = 4.35
RADAR_TO_CAMERA_M = 1.52
VEHICLE_SURROUND_WIDTH_M = 1.05
VEHICLE_SURROUND_LENGTH_M = 1.85
VEHICLE_HEIGHT_M = 1.35
VEHICLE_SURROUND_HEIGHT_MULTIPLIER = 3.0
VEHICLE_LANE_CHANGE_SLOPE = 0.0
VEHICLE_AA_SCALE = 3
VEHICLE_CORNER_RADIUS_PX = 7.5
