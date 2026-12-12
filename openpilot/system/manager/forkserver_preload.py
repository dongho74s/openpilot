"""Imported once by the manager's forkserver, the process the spawn=True daemons are forked from (process.py).

A fresh interpreter for each of these daemons held its own copy of everything it imported: 236 MB for the six that
always run on the comma 4 (2026-12-13), and each also re-runs manager.py as __mp_main__. Forked from here they share
one copy, 74 MB in all. Freezing keeps a child's garbage collector from writing to (and so copying) the shared objects.
Daemons not listed still work: they import their own module in the child, as before."""
import gc
import importlib
import traceback

MODULES = (
  "openpilot.system.manager.manager",   # every child re-runs it as __mp_main__; its imports are then already loaded
  "openpilot.selfdrive.carrot.carrot_man",
  "openpilot.selfdrive.navdy.bridge",
  "openpilot.system.wayon_cloud_uploader",
  "openpilot.system.wayon_impactd",
  "openpilot.system.wayon_live_stream",
  "openpilot.system.wayon_remote_relay",
)


def preload(modules=MODULES) -> list[str]:
  failed = []
  for name in modules:
    try:
      importlib.import_module(name)
    except Exception:
      # the child imports it again and fails there, where the manager reports it; the forkserver must stay up
      traceback.print_exc()
      failed.append(name)
  gc.collect()
  gc.freeze()
  return failed


preload()
