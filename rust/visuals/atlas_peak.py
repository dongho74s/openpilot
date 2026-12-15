"""Measure one complete sprite load in a fresh process. Select the draw module via PYTHONPATH."""
import resource
import sys

import cluster_layout2 as layout
import cluster_layout2_draw as draw


def main():
  rl = draw.rl
  rl.set_trace_log_level(rl.TraceLogLevel.LOG_WARNING)
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(960, 240, "HUD sprite memory")
  renderer = draw.Layout2DrawMixin()
  try:
    kinds, textures = renderer._l2_vehicle_sprites()
    assert set(kinds) == {*layout.SPRITE_KINDS, layout.EGO_SPRITE_KIND}
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    mib = rss / (1048576 if sys.platform == "darwin" else 1024)
    print(f"{len(textures)} sprites, peak RSS {mib:.2f} MiB")
  finally:
    renderer._close_layout2_sprites()
    rl.close_window()


if __name__ == "__main__":
  main()
