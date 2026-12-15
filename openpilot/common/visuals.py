"""Optional Rust kernels. Only import an ABI-matched local build, never build on startup."""
import os
import sys


def native_visuals(component):
  enabled = os.environ.get("CARROT_RUST_VISUALS", "all").split(",")
  if sys.version_info < (3, 12) or ("all" not in enabled and component not in enabled):
    return None
  try:
    from openpilot.common import _carrot_visuals
  except (ImportError, OSError):
    return None
  if getattr(_carrot_visuals, "ABI", None) == 5:
    return _carrot_visuals
  return None
