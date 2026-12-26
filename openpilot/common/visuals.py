"""Optional Rust kernels. Only import an ABI-matched build, never build on startup.

A local build next to this file wins. Otherwise ARM64 Linux devices use the tracked
build in prebuilt/aarch64, which survives `git clean` during updates.
"""
import importlib.machinery
import importlib.util
import os
from pathlib import Path
import platform
import sys

ABI = 5
MODULE = "openpilot.common._carrot_visuals"
PREBUILT = Path(__file__).with_name("prebuilt") / "aarch64" / "_carrot_visuals.so"


def _load_prebuilt():
  loaded = sys.modules.get(MODULE)
  if getattr(loaded, "__file__", None) == str(PREBUILT):
    return loaded
  loader = importlib.machinery.ExtensionFileLoader(MODULE, str(PREBUILT))
  module = importlib.util.module_from_spec(importlib.util.spec_from_file_location(MODULE, PREBUILT, loader=loader))
  loader.exec_module(module)
  sys.modules[MODULE] = module
  return module


def _load():
  """Return (module, source) or (None, reason)."""
  try:
    from openpilot.common import _carrot_visuals
    if getattr(_carrot_visuals, "ABI", None) == ABI:
      return _carrot_visuals, "prebuilt" if _carrot_visuals.__file__ == str(PREBUILT) else "local"
    reason = "local ABI mismatch"
  except (ImportError, OSError) as e:
    reason = f"local: {e}"
  if sys.platform != "linux" or platform.machine() != "aarch64":
    return None, reason
  try:
    module = _load_prebuilt()
  except (ImportError, OSError) as e:
    return None, f"{reason}; prebuilt: {e}"
  if getattr(module, "ABI", None) == ABI:
    return module, "prebuilt"
  return None, f"{reason}; prebuilt ABI mismatch"


def _report(component, active, detail):
  # Falling back is silent on screen, so leave one line per process in the log.
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("rustVisuals", component=component, active=active, detail=detail)
  except Exception:
    pass  # Logging must never decide whether the display starts.


def native_visuals(component):
  enabled = os.environ.get("CARROT_RUST_VISUALS", "all").split(",")
  if sys.version_info < (3, 12) or ("all" not in enabled and component not in enabled):
    _report(component, False, "disabled")
    return None
  module, detail = _load()
  _report(component, module is not None, detail)
  return module
