#!/usr/bin/env python3
"""Takes Hyuk's HLV cluster (leehyuk1108/carrotpilot, WIP-FR) into cluster/hlv/ as it is; only the imports and asset paths change.

The HLV screens (ClusterHudDisplayMode 11 and 12) live apart from our own layouts, which share many file names with them.
Never edit the copied files by hand: what is ours is in hlv/view.py, hlv/live.py, hlv/road_video.py and hlv/cluster_config.py.

  git fetch https://github.com/leehyuk1108/carrotpilot WIP-FR && python3 tools/sync_hlv.py FETCH_HEAD
"""
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parents[1]
REPO = Path(subprocess.check_output(["git", "rev-parse", "--show-toplevel"], cwd=HERE, text=True).strip())
CARROT = "openpilot/selfdrive/carrot"
MODULES = """ar ar_draw ffsd_camera ffsd_cars ffsd_draw ffsd_ego ffsd_road ffsd_scene ffsd_signal ffsd_world lanes layout2 layout2_draw
layout3 layout3_draw map reverse reverse_draw road road_draw roadmarks sport sport_draw window window_draw""".split()
NAMES = "|".join([*MODULES, "config"])     # config: our own few constants (hlv/cluster_config.py)
CAR_FILES = [f"ego_{car}_{part}" for car in ("bolt", "elantra", "traverse") for part in ("glow.png", "mesh.bin", "skin.jpg")]


def ours(source: str) -> str:
  package = "openpilot.selfdrive.carrot.cluster"
  source = re.sub(rf"\bfrom {package} import (cluster_(?:{NAMES}))\b", rf"from {package}.hlv import \1", source)
  source = re.sub(r"(import cluster_\w+ as L2), cluster_rust\b", rf"\1\n  from {package} import cluster_rust", source)
  source = re.sub(rf"\bfrom {package}\.(cluster_(?:{NAMES})) import", rf"from {package}.hlv.\1 import", source)
  source = re.sub(rf"^(\s*)import (cluster_(?:{NAMES}))\b", r"\1from hlv import \2", source, flags=re.M)
  source = re.sub(rf"\bfrom (cluster_(?:{NAMES})) import", r"from hlv.\1 import", source)
  source = source.replace("Path(__file__).resolve().parents[2]", "Path(__file__).resolve().parents[3]")
  source = source.replace("Path(__file__).resolve().parents[1]", "Path(__file__).resolve().parents[2]")
  return source.replace("Path(__file__).resolve().parent /", "Path(__file__).resolve().parents[1] /")


def main(ref: str) -> None:
  def read(path: str) -> bytes:
    return subprocess.check_output(["git", "show", f"{ref}:{CARROT}/{path}"], cwd=REPO)

  for name in MODULES:
    (HERE / "hlv" / f"cluster_{name}.py").write_text(ours(read(f"cluster/cluster_{name}.py").decode()))
  assets = ["cluster/assets/clay_vehicles.npz", "cluster/assets/lane_arrows.png", *(f"web/assets/pretty/{name}" for name in CAR_FILES)]
  assets += [f"cluster/assets/images/{name}.png" for name in
             ("car_rear_and_tire_marks", "ego_top_car", "ego_top_traverse", "hold_brakesignal_letter", "steeringwheel")]
  for path in assets:
    target = HERE.parent / path
    data = read(path)
    if target.exists() and target.read_bytes() != data:
      print(f"kept our own {path}")
      continue
    target.write_bytes(data)
  commit = subprocess.check_output(["git", "rev-parse", ref], cwd=REPO, text=True).strip()
  (HERE / "hlv" / "UPSTREAM").write_text(f"leehyuk1108/carrotpilot WIP-FR {commit}\n")


if __name__ == "__main__":
  main(sys.argv[1])
