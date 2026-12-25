#!/usr/bin/env python3
"""Build the optional Python extension offline after cargo fetch. No device access."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
TARGET = "aarch64-unknown-linux-gnu"
PREBUILT = HERE.parents[1] / "openpilot/common/prebuilt/aarch64"


def sha256(path):
  return hashlib.sha256(path.read_bytes()).hexdigest()


def source_hashes():
  paths = [HERE / "Cargo.toml", HERE / "Cargo.lock", *sorted((HERE / "src").glob("*.rs"))]
  return {path.relative_to(HERE).as_posix(): sha256(path) for path in paths}


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--arm64", action="store_true", help="cross-build Linux/ARM64 for staging, using zig cc")
  parser.add_argument("--offline", action="store_true")
  parser.add_argument("--install-prebuilt", action="store_true",
                      help="with --arm64, also replace the tracked build that devices use")
  args = parser.parse_args()
  if args.install_prebuilt and not args.arm64:
    parser.error("--install-prebuilt needs --arm64")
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
    # The tracked build is public: keep this computer's paths out of panic messages.
    cargo_home = Path(env.get("CARGO_HOME") or Path.home() / ".cargo")
    env["CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS"] = " ".join(
      f"--remap-path-prefix={old}={new}" for old, new in ((cargo_home, "/cargo"), (HERE, "/visuals")))
    dest = target / "stage" / "openpilot/common"
    dest.mkdir(parents=True, exist_ok=True)
  elif sys.platform == "darwin":
    env["CARGO_TARGET_AARCH64_APPLE_DARWIN_RUSTFLAGS" if os.uname().machine == "arm64"
        else "CARGO_TARGET_X86_64_APPLE_DARWIN_RUSTFLAGS"] = "-C link-args=-Wl,-undefined,dynamic_lookup"
    extension = ".dylib"
  subprocess.run(command, cwd=HERE, env=env, check=True)
  built = target / "release" / ("lib_carrot_visuals" + extension)
  install(built, dest)
  if args.install_prebuilt:
    PREBUILT.mkdir(parents=True, exist_ok=True)
    install(built, PREBUILT)
    manifest = {"target": TARGET, "sha256": sha256(built), "sources": source_hashes()}
    (PREBUILT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


def install(built, dest):
  output = dest / "_carrot_visuals.so"
  with tempfile.TemporaryDirectory(dir=dest) as temp:
    staged = Path(temp) / output.name
    shutil.copy(built, staged)
    staged.replace(output)
  print(output)


if __name__ == "__main__":
  main()
