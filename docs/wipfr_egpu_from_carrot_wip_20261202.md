# WIP-FR eGPU: 원본 carrot-wip 최신으로 맞춤 (2026-12-02)

사용자 요청: "huni6 cluster_egpu처럼 우리 브랜치에서도 eGPU 지원". cluster_egpu의 eGPU는 ajouatom carrot-wip(2026-11-17
`2b202df1`)의 USB eGPU 지원을 6월 당근 구조로 옮긴 것이다. WIP-FR은 이미 같은 원본의 10/15 무렵 eGPU 코드를 갖고 있고 폴더 구조도
원본과 같아서, cluster_egpu를 거치지 않고 원본 carrot-wip 최신(`88cf5e9d`, 2026-12-01)에서 eGPU 부분만 3자 병합했다(공통 조상 `98ded8c2`).

## 가져온 것

- eGPU 실행부: `selfdrive/modeld/big_model.py`, `egpu_recovery.py`, `egpu_usb_wait.py`, `egpu_worker_progress.py`, `precompiled_*.py`와
  새 파일 `egpu_output_recovery.py`, `egpu_rejection.py`, `egpu_usb_wrap.py`, `output_validation.py`, 격리 런타임 `modeld/runtimes/`.
  원본 수정 예: USB 링 버퍼 넘김 처리(11/04), 고정 전송 컴파일·TLB 오류 복구(11/01), 격리된 시간 초과 재부팅 뒤 재시도(11/06).
- 모델 카탈로그: `common/big_model_catalog.py`, `modeld/model_catalog/`, `modeld/model_library.py`. eGPU 모델을 N16 Nav(기본)·Flip Flop·
  Light speed·Light speed 2에서 고른다. MD v3는 원본처럼 은퇴(오프로드에서 eGPU 파일만 정리, 사용 중·선택 모델은 보호, 저장 폴더 밖 경로 거부).
- 당근웹: 도구에 'eGPU 주행 모델' 고르기(`model_library.js`, 대화상자 안에 기존 eGPU 카드), 서버 `/api/egpu/model/library`,
  원본이 더한 eGPU 화면 번역 키 27개(USB 넘겨받기 사유 등).
- eGPU 워커가 쓰는 `generic_model_runtime.py`·`local_gpu_warp.py`(내비 입력 규약, 런타임별 전송, 상태 복구)와 `common/runtime_diagnostics.py`(선택 인자만 추가).
  처음 커밋에 빠져 워커가 import부터 실패했다(후속 커밋 `16b33dc3`).
- 시작 스크립트: 부팅마다 한 번 고른 모델을 고정(`python3 -m openpilot.common.big_model_catalog`). 원본은 실패하면 오픈파일럿을 안 띄우지만,
  여기서는 실패해도 기본값(N16)으로 계속 뜬다. 당근웹 서버보다 먼저 한다: `big_model`은 기본 매니페스트를 import 때 읽어서, 웹이 먼저 뜨면
  그 부팅 내내 고른 모델을 '컴파일 안 됨'으로 보여 줄 수 있었다(Codex 검토).

## 가져오지 않은 것과 이유

- `modeld.py`: 원본 변경은 eGPU와 무관(경계 관찰, 테슬라 방향지시, 카메라 간격 기록 등). eGPU 연결부(`PrecompiledModelState`, `EgpuRecovery`)는
  양쪽이 같다. 지도·내비 입력은 `navigation/map_client.py`가 만드는데, 우리 판은 젯슨 N16 전용이라 eGPU를 막고 있었다(처음 커밋에서 eGPU N16이
  0을 받음, Codex 검토로 확인). eGPU 분기를 따로 두어, 워커가 이미 받아들인 자기 입력(`nav_map` (1,1,256,256), `navigation` (47,) 또는 (1,47))이
  있으면 젯슨과 같은 값을 넣는다. 젯슨 규칙은 그대로다.
- 젯슨(`modeld/jetlink/`, `common/jetson_model.py`): 원본은 eGPU와 젯슨이 한 선택을 공유하지만, 우리 젯슨은 트래버스의 N16 전용 엄격 선택
  (`jetson_selection.py`)이라 그대로 둔다. 그래서 화면 문구를 "eGPU 전용, 젯슨은 별개로 N16"으로 고쳤다.
- 내장 모델 변경(Cheddar, CD210 고정), 신호 비교 실험, SPAS, 내비 렌더러 등: eGPU와 무관하고 eGPU 없는 차의 주행이 바뀐다.
- cluster_egpu의 AMD 펌웨어 고정(`egpu_firmware.py`): AGNOS 18.4 대비책이다. WIP-FR은 AGNOS 19.8-carrot-bt1을 요구하고, 19.8의
  `/lib/firmware/amdgpu`에는 런타임이 고정한 RX 9060 XT 펌웨어 8개가 해시까지 같다(cluster_egpu 문서). 트래버스(19.8)에도 같은 8개 파일이 있다.

## Codex 교차검토 (2026-12-02, 세션 01a23253, 대상 406c7fdf)

- P1 워커 의존성 누락: 확인됨 → `16b33dc3`에서 해결(재현 코드로 import·생성자·내비 메타데이터 통과 확인).
- P1 eGPU N16 지도·내비 입력 0: 확인됨 → `map_client._supports` eGPU 분기.
- P2 웹 서버가 선택 고정보다 먼저 import: 가능성 있음 → 고정을 웹 시작 앞으로.
- 재검토(`406c7fdf → 16b33dc3 → 5c9680ab`): 세 건 모두 해결 확인, 새 결함 없음. 실제 runner까지 이은 지도 입력(두 내보내기 형식),
  비-eGPU 객체 144가지 판정이 고치기 전과 같음, eGPU 만료·재시도 54가지, 시작 블록 순서 4조합, 복구 메서드 실제 클래스 연결을 확인.
  남은 것: eGPU 내비 진단(`nav_input_status`)은 eGPU 쪽에선 웹·상태 파일로 안 나간다(젯슨 전용 발행). 실기기 미검증.

## 검증

- 맥: 가져온 eGPU 시험 352개 통과. modeld 전체는 원래 HEAD에서도 맥에서 실패하던 41개(helpers·jetlink·신호 실험·big_model 1) 외에
  새 실패 없음(최종 40 실패/764 통과, 이전 41/705). navigation 339 통과(원래 실패하던 test_provenance 3개 동일). 서버 eGPU 60개, 당근웹 1015개(맥 전용 1개 제외), UI eGPU 표시·USB 진단 통과,
  시작 순서 시험은 원래 실패하던 것만 실패. `bash -n launch_chffrplus.sh` 통과.
- 맥에서 고르기 흐름: 저장 폴더를 임시로 두고 Light speed를 고르면 같은 부팅은 N16 유지, 다음 부팅 고정 뒤 eGPU 매니페스트가
  `comma-light-speed-c7cbe5de-33ba0928`로 바뀜(네트워크 없이 카탈로그 고정값).
- 못 한 것: 실제 eGPU 실기기(가진 기기는 EV6 콤마뿐이고 cluster_egpu를 쓰는 중). 모델 내려받기·워커·주행 출력은 기기에서 확인해야 한다.
