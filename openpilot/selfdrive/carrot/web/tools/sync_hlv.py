#!/usr/bin/env python3
"""Takes the web's HLV mode (leehyuk1108/carrotpilot, WIP-FR) into src/features/drive/contents/traverse_hlv/ as it is.

It lives apart from our own pretty mode (traverse_live/), which shares most file names with it. Never edit the copied
files by hand: what is ours is in traverse_hlv_comma/.

  git fetch https://github.com/leehyuk1108/carrotpilot WIP-FR && python3 tools/sync_hlv.py FETCH_HEAD && npm run build
"""
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parents[1]
REPO = Path(subprocess.check_output(["git", "rev-parse", "--show-toplevel"], cwd=HERE, text=True).strip())
WEB = "openpilot/selfdrive/carrot/web"
CONTENTS = "src/features/drive/contents"
ASSETS = ["clay.json", "clay.png", *(f"clay_{kind}_mesh.bin" for kind in ("car", "moto", "ped", "truck"))]


def main(ref: str) -> None:
  def read(path: str) -> bytes:
    return subprocess.check_output(["git", "show", f"{ref}:{WEB}/{path}"], cwd=REPO)

  target = HERE / CONTENTS / "traverse_hlv"
  target.mkdir(exist_ok=True)
  for old in target.glob("*.js"):
    old.unlink()
  todo, done = ["ffsd_view.js", "ffsd_road3d.js"], set()
  while todo:
    name = todo.pop()
    if name in done:
      continue
    done.add(name)
    source = read(f"{CONTENTS}/traverse_live/{name}")
    (target / name).write_bytes(source)
    todo += re.findall(r"from '\./([\w.]+)'", source.decode())
  for name in ASSETS:
    (HERE / "assets/pretty" / name).write_bytes(read(f"assets/pretty/{name}"))
  commit = subprocess.check_output(["git", "rev-parse", ref], cwd=REPO, text=True).strip()
  (target / "UPSTREAM").write_text(f"leehyuk1108/carrotpilot WIP-FR {commit}\n")


if __name__ == "__main__":
  main(sys.argv[1])
