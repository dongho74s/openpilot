from __future__ import annotations


_loaded = False


def load_commands() -> None:
  global _loaded
  if _loaded:
    return

  from . import chestnut as _chestnut
  from . import drivelog as _drivelog
  from . import help as _help
  from . import vision_test as _vision_test
  from . import web_intro as _web_intro
  from . import web_lab as _web_lab

  del _chestnut, _drivelog, _help, _vision_test, _web_intro, _web_lab
  _loaded = True
