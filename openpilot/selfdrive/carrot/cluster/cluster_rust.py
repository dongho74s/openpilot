"""Use only the renderer's own rlgl context. Standalone HUD copies can omit openpilot."""
from threading import local

try:
  from openpilot.common.visuals import native_visuals
except ImportError:
  _native = None
else:
  _native = native_visuals("cluster")


_context = local()
_pyray = None


def _functions(rl):
  global _pyray
  if _pyray is None:
    import pyray
    _pyray = pyray
  if rl is not _pyray or not rl.rl.IsWindowReady():
    return None
  # PyO3's rlgl binding is deliberately confined to its creating thread.
  if getattr(_context, 'library', None) is not rl.rl:
    _context.functions = _native.bind_rlgl()
    _context.library = rl.rl
  return _context.functions


def _line(points):
  return [(p.forward_m, p.lateral_m) for p in points]


def road_mesh(view, model_path, pal):
  left, right, path = _line(view.left_edge), _line(view.right_edge), _line(view.path)
  surface = _native.road_surface(left, right, path or _line(model_path), pal.road)
  lanes = [(_line(points), style in ("dashed", "dash", "broken"), alpha) for points, style, alpha in view.lanes]
  edges = [(_line(points), alpha) for points, alpha in view.edges]
  lines = _native.road_lines(lanes, edges, path, view.travel_m, view.path_opacity, pal.lane, pal.accent,
                             list(view.path_accel), pal.warn, pal.red)
  return surface, lines


def prepare(rl, view, state, pal):
  if _native is None:
    return None
  try:
    functions = _functions(rl)
    if not functions:
      return None
    return (*road_mesh(view, state.model_path, pal), functions)
  except (AttributeError, ImportError, TypeError, ValueError, OverflowError):
    return None


def prepare_beams(rl, left, right, beam, color):
  if _native is None:
    return None
  try:
    functions = _functions(rl)
    if not functions:
      return None
    mesh = _native.headlights(_line(left), _line(right), beam, color)
    return (mesh, functions) if mesh is not None else None
  except (AttributeError, ImportError, TypeError, ValueError, OverflowError):
    return None


def pack_atlas(sizes, align, max_side):
  if _native is not None and sizes and all(type(w) is int and type(h) is int and w > 0 and h > 0 for w, h in sizes):
    return _native.pack_atlas(sizes, align, max_side)
  return None
