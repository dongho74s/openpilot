from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path

from ..registry import register_command


FLASH_PATH = Path(__file__).resolve().parents[5] / "system" / "hardware" / "chestnut" / "flash.py"
LOG_PATH = Path("/tmp/chestnut_flash.log")
LOCK_PATH = "/tmp/chestnut_flash.lock"
LOCK_BUSY = 75


def _flash():
  # The flasher only needs the standard library; load the file alone, and only when the command runs.
  spec = importlib.util.spec_from_file_location("chestnut_flash", FLASH_PATH)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


def _parked() -> bool:
  from openpilot.common.params import Params
  params = Params()
  return params.get_bool("IsOffroad") and not params.get_bool("IsOnroad")


def _status() -> tuple[str | None, str]:
  flash = _flash()
  _, _, product = flash.find_chestnut()
  bundled = flash.image_product(flash.FIRMWARE_PATH.read_bytes())
  print(f"보드 펌웨어:   {product or '체스트넛이 연결되지 않았습니다'}")
  print(f"설치할 펌웨어: {bundled}")
  return product, bundled


def _update() -> int:
  product, bundled = _status()
  if product is None:
    return 1
  if product == bundled:
    print("이미 최신입니다.")
    return 0
  if not _parked():
    print("주차하고 시동을 끈 뒤 다시 실행하세요.")
    return 1

  print("설치합니다. 끝날 때까지 전원과 케이블을 건드리거나 시동을 걸지 마세요.", flush=True)
  command = ["flock", "-n", "-E", str(LOCK_BUSY), LOCK_PATH, sys.executable, "-u", str(FLASH_PATH)]
  if os.geteuid() != 0:
    command = ["sudo", "-n", *command]
  # Own session and a log file: a closed browser or lost Wi-Fi must not stop a half-written flash.
  with LOG_PATH.open("wb") as log:
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
  with LOG_PATH.open("rb") as log:
    while True:
      done = process.poll() is not None
      text = log.read().decode("utf-8", errors="replace")
      if text:
        print(text, end="", flush=True)
      if done:
        break
      time.sleep(0.3)

  if process.returncode == LOCK_BUSY:
    print("이미 설치 중입니다. 끝날 때까지 기다리세요.")
    return 1
  if process.returncode != 0:
    print(f"설치하지 못했습니다. 전원을 끄지 말고 이 화면을 보관하세요. 기록: {LOG_PATH}")
    return 1
  _, _, product = _flash().find_chestnut()
  if product == bundled:
    print("설치 완료. 콤마를 재부팅하세요.")
  else:
    print("기록 완료. 보드 전원이 꺼졌다 켜지면 적용됩니다. 그 뒤 'carrot chestnut'으로 확인하세요.")
  return 0


@register_command(
  name="chestnut",
  summary="eGPU 체스트넛 보드의 펌웨어를 확인하고 설치합니다.",
  usage="carrot chestnut [update]",
)
def run(args: list[str]) -> int:
  if not args or args[0].lower() == "status":
    _status()
    return 0
  if args == ["update"]:
    return _update()
  print("사용법: carrot chestnut [update]")
  return 2
