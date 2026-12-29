from __future__ import annotations

import time

from ..registry import register_command

USAGE = "carrot drivelog [setup 계정/저장소 | test | off | can on | can off]"


def _sync():
  # numpy and the log reader load only when the command runs
  from openpilot.selfdrive.carrot import drive_log_sync
  return drive_log_sync


def _status(sync) -> int:
  config, state = sync.config, sync.state
  if not config.get("repo"):
    print("아직 등록한 저장소가 없습니다. 'carrot drivelog setup 계정/저장소'로 시작하세요.")
    return 0
  print(f"저장소: {config['repo']}")
  print(f"자동 올리기: {'켜짐' if config.get('enabled') else '꺼짐'}")
  left = sync.can_left()
  print(f"저속 CAN(버튼 신호): {f'켜짐, {left / 86400:.0f}일 뒤 저절로 꺼짐' if left else '꺼짐'}")
  if state.get("at"):
    print(f"마지막으로 올린 때: {time.strftime('%Y-%m-%d %H:%M', time.localtime(state['at']))}")
  if state.get("error"):
    print(f"마지막 오류: {state['error']}")
  return 0


@register_command(
  name="drivelog",
  summary="차선 변경 분석용 주행 기록을 내 비공개 GitHub 저장소에 올립니다.",
  usage=USAGE,
)
def run(args: list[str]) -> int:
  module = _sync()
  sync = module.Sync()
  try:
    if not args or args == ["status"]:
      return _status(sync)
    if len(args) == 2 and args[0] == "setup":
      key = sync.setup(args[1])
      print("1. 이 주소를 여세요:")
      print(f"   https://github.com/{args[1]}/settings/keys/new")
      print("2. Key 칸에 아래 한 줄을 붙여넣고, 'Allow write access'를 켠 뒤 Add key를 누르세요:")
      print(f"   {key}")
      print("3. 여기서 'carrot drivelog test'를 실행하세요. 성공하면 자동 올리기가 켜집니다.")
      return 0
    if args == ["test"]:
      sync.test()
      print("연결됐습니다. 이제 주차하거나 시동을 끄면 최근 주행 기록을 올립니다.")
      return 0
    if args == ["off"]:
      if sync.config.get("repo"):
        sync.set_enabled(False)
      print("자동 올리기를 껐습니다. 이미 올린 기록은 GitHub에 남아 있습니다.")
      return 0
    if args in (["can", "on"], ["can", "off"]):
      on = args[1] == "on"
      if on and not sync.config.get("enabled"):
        print("먼저 자동 올리기를 켜세요: carrot drivelog test")
        return 1
      if sync.config.get("repo"):
        sync.set_can(on)
      if on:
        print(f"앞으로 {module.CAN_DAYS}일 동안 저속 CAN(버튼·문·공조 신호)도 함께 올립니다. 그 뒤에는 저절로 꺼집니다.")
        print("알려진 와이파이 암호·스마트키·차대번호·위치 신호는 뺍니다. 정체를 모르는 신호는 들어가니 저장소를 비공개로 두세요.")
      else:
        print("저속 CAN 올리기를 껐습니다. 이미 올린 것은 GitHub에 남아 있습니다.")
      return 0
  except module.SyncError as error:
    print(error)
    return 1
  print(f"사용법: {USAGE}")
  return 2
