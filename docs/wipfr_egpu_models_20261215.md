# WIP-FR eGPU 빅 모델 7개 추가 (2026-12-15)

사용자 요청: cluster_egpu에서 더한 빅 모델을 WIP-FR에서도 고르고 쓰게 하기.

WIP-FR은 12/02에 원본 carrot-wip(`88cf5e9d`)의 eGPU 모델 고르기를 가져왔다(`docs/wipfr_egpu_from_carrot_wip_20261202.md`).
그때 목록은 N16 Nav(기본)·Flip Flop·Light speed·Light speed 2였다. 이번에는 huni6 cluster_egpu에서 12/07~12/11에 더한 모델과,
그 모델을 돌리는 데 필요한 런타임 코드만 옮겼다. 디자인·계기판·전원 메뉴 같은 나머지 cluster_egpu 변경은 옮기지 않았다.

## 옮긴 것 (cluster_egpu 커밋 → 이 브랜치)

| cluster_egpu | 내용 |
|---|---|
| `1b1561a5` | Fairy Tale(`e62c2ae9`), e0623b24(`16882f16`) 목록 추가 |
| `3c5c3b01` | Mountain Dew(`256f2178`), Train Track(`965bc2f7`) 목록 추가 |
| `3ae761a7` | 순환 상태 두 버퍼(콤마 #39534와 같은 수정). `next_state` 출력을 읽고 있는 `state` 입력 버퍼에 덮어쓰지 않는다 |
| `2b300e2d` | Springbock(`165e00a3`)·Impala(`449d3c61`)·Warthog(`9160ccee`)와 tinygrad `9ae5c0bd` 런타임 대응(`lower_and_compile` 새 위치, `Tensor.export` 복사 캡처) |
| `abd5eecf` | 목록의 모든 모델에 런타임 해시 고정(`egpu_runtime_sha256`), `9ae5c0bd` 런타임일 때만 `HCQ_RUNTIME_DEV=CPU:LLVM` |

모델 파일은 cluster_egpu와 같은 `leehyuk1108/carrotpilot` 깃허브 릴리스(`egpu-<모델>-<해시 8자리>`)에서 받는다. 다시 만들거나 올리지 않았다.

| 모델 | eGPU 런타임 | 젯슨 |
|---|---|---|
| Fairy Tale, e0623b24 | `96c6ecc9…`(Light speed 2와 같음) | 안 됨 |
| Mountain Dew | `90970e01…`(N16과 같음) | 안 됨 |
| Train Track | `c7c58622…`(Flip Flop과 같음) | 안 됨 |
| Springbock, Impala, Warthog | `f0660608…`(tinygrad `9ae5c0bd`, 새 런타임) | 안 됨 |

## 옮기지 않은 것

- cluster_egpu의 AMD 펌웨어 고정(`egpu_firmware.py`)과 그에 딸린 `precompiled_model.py`·`precompiled_worker.py` 줄: AGNOS 18.4 대비책이다.
  WIP-FR은 AGNOS 19.8을 쓰고, 19.8에는 런타임이 고정한 펌웨어 8개가 해시까지 같다(12/02 기록과 같은 판단). `9ae5c0bd` 런타임의
  펌웨어 목록도 `ec91b74b`와 같다(cluster_egpu 문서).
- 젯슨 경로: 그대로다. `jetson_selection.py`는 N16만 받는다.

## 젯슨에서 안 되는 이유 (트래버스)

트래버스는 콤마 USB에 젯슨 Orin NX가 붙어 있고, 젯슨은 이 eGPU 선택과 별개로 N16을 돌린다. 젯슨과 eGPU는 같은 포트를 같이 못 쓴다.
그래서 이번 7개 모델은 **트래버스에 젯슨 대신 eGPU를 꽂았을 때만** 돈다.

- 모델 파일 종류가 다르다: eGPU용은 AMD gfx1200으로 컴파일된 tinygrad PKL이고, 젯슨은 ONNX를 받아 TensorRT 10.3 엔진을 만든다.
- 콤마 쪽 계약은 통과한다: 7개 모델의 젯슨 명세(`model_catalog/<모델>.json`)를 `jetlink/contracts.validate_model_spec`에 넣으면 모두 통과한다
  (상태 되먹임 3개, 내비 입력 없음, 출력 18452칸). ONNX 크기는 766~792MB로 젯슨에서 도는 N16(815MB)보다 작다.
- 막히는 곳:
  1. 콤마 `jetson_selection.py`가 N16 해시만 받는다.
  2. 젯슨 쪽 덮어쓰기 설치(`carrot_n16_overlay`, 10/21)가 N16 계약만 받는다. 원본처럼 모델을 고르려면 원본 관리자 키로 서명한
     `jetson_release`가 필요한데, 7개 모델에는 없다(서명 키가 우리에게 없음).
  3. TensorRT 엔진을 젯슨(8GB)에서 모델마다 새로 만들어야 한다. N16 때는 빈 캐시에서 만들다 GPU 메모리 할당 실패가 났고,
     서비스를 멈추고 따로 만들어야 했다(`docs/n16_installation_20261021.md`).
- 젯슨에서 돌리려면 위 1~3을 새로 만들고 모델마다 실기기에서 엔진 생성·지연·출력 검증을 해야 한다. 이번 범위에는 넣지 않았다.

## 시험을 고친 곳

- `test_generic_model_runtime.py`, `test_local_gpu_warp.py`: 원본 시험이 옛 방식(`next_state` 출력 = `state` 입력 같은 버퍼)을 확인하고 있어서
  두 버퍼 방식(다른 버퍼, 호출 뒤 바꿈)을 확인하게 고쳤다.
- `test_model_library.py`: cluster_egpu에서 가져왔다(모델 목록, 런타임 고정, `9ae5c0bd` LLVM 지정, 새 부팅 선택이 eGPU 매니페스트로 이어지는지).
- `test_generic_state_swap.py`: cluster_egpu에서 가져왔다.

## 검증 (맥)

- modeld 시험: 842 통과. 실패 7개·수집 오류 1개는 기준(`211739a7`)과 똑같다(맥에 없는 네이티브 모듈).
- 당근웹 서버 849 통과, 내비 343 통과, 공통·UI eGPU 시험: 실패 목록이 기준과 같다(맥 환경 원인).
- 당근웹 node 시험 1077개 중 1076 통과. 실패 1개는 기준에도 있는 AR 투영 시험(맥에 `python` 명령이 없음).
- 실제 설치 흐름: 이 브랜치 코드(`big_model.ensure_big_model` → `precompiled_model.ensure_precompiled`)로 공개 깃허브 릴리스에서
  런타임마다 한 모델씩, 로그인 없이 받아 설치 판정까지 돌렸다. 넷 다 PKL 해시 일치, `precompiled.json`의 런타임이 목록 고정값과 일치,
  런타임 풀림, 설치 뒤 `installed()`가 다시 같은 파일을 돌려줌. 대상은 `gfx1200`.

  | 모델 | 걸린 시간 | 런타임 |
  |---|---|---|
  | Fairy Tale | 59초 | `96c6ecc9` |
  | Mountain Dew | 70초 | `90970e01` |
  | Train Track | 46초 | `c7c58622` |
  | Springbock | 54초 | `f0660608` |

  e0623b24·Impala·Warthog는 같은 런타임을 쓰는 모델이 통과해서 따로 돌리지 않았다(cluster_egpu에서 12/07·12/11에 같은 릴리스로 통과).
- 당근웹 목록 응답(`model_library.status()`): 11개가 나오고, Springbock을 고르면 이번 부팅은 N16, 다음 부팅부터 적용으로 잡힌다.

## 못 한 것

- eGPU를 꽂은 실기기에서 로드·추론·주행. 실제 eGPU가 붙은 콤마는 EV6(cluster_egpu)뿐이다.
- 트래버스 콤마에서의 확인: 기기에는 아직 반영하지 않았다. 반영해도 젯슨이 붙어 있으면 이 선택은 쓰이지 않는다.
