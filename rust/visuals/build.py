#!/usr/bin/env python3
"""Build the optional Python extension offline after cargo fetch. No device access."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
TARGET = "aarch64-unknown-linux-gnu"


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--arm64", action="store_true", help="cross-build Linux/ARM64 for staging, using zig cc")
  parser.add_argument("--offline", action="store_true")
  args = parser.parse_args()
  env = os.environ.copy()
  target = HERE / "target"
  env["CARGO_TARGET_DIR"] = str(target)
  command = ["cargo", "build", "--release", "--locked"]
  if args.offline:
    command.append("--offline")
  dest = HERE.parents[1] / "openpilot" / "common"
  extension = ".so"
  if args.arm64:
    target = target / TARGET
    env["PYO3_CROSS_PYTHON_VERSION"] = "3.12"
    command[1] = "zigbuild"
    command += ["--target", TARGET + ".2.31"]
    dest = target / "stage" / "openpilot/common"
    dest.mkdir(parents=True, exist_ok=True)
  elif sys.platform == "darwin":
    env["CARGO_TARGET_AARCH64_APPLE_DARWIN_RUSTFLAGS" if os.uname().machine == "arm64"
        else "CARGO_TARGET_X86_64_APPLE_DARWIN_RUSTFLAGS"] = "-C link-args=-Wl,-undefined,dynamic_lookup"
    extension = ".dylib"
  subprocess.run(command, cwd=HERE, env=env, check=True)
  output = dest / "_carrot_visuals.so"
  with tempfile.TemporaryDirectory(dir=dest) as temp:
    staged = Path(temp) / output.name
    shutil.copy(target / "release" / ("lib_carrot_visuals" + extension), staged)
    staged.replace(output)
  print(output)


if __name__ == "__main__":
  main()
