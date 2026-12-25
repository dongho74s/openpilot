# WIP-FR 표시 및 웹 조회용 Rust 모듈

기준 커밋은 `b66785fe`다. Python 프로세스와 기존 Cython 가속을 유지하고, 반복 연산을 PyO3 확장 한 개로 묶었다. 별도 데몬이나 시작 시 컴파일은 없다.

| 선택값 | Rust로 처리하는 부분 | 기존 처리 유지 |
| --- | --- | --- |
| `cluster` | 외장 계기판 모드 2·3의 도로, 차선, 경로, 전조등 정점과 색상, rlgl 그리기, 이미지 배치 | 레이아웃, 폰트, 애니메이션, 화면 전송 |
| `ui` | 경로 보간, 점선 분할, 콤마4 점선 양쪽 좌표 | NumPy 투영, 화면 경계 처리, 기존 그리기 |
| `web` | `/api/settings`, `/api/settings/snapshot`, `/api/params_bulk`, `/api/live_runtime` 조회 응답의 UTF-8 JSON 인코딩 | aiohttp, 압축, 쓰기 API, 웹소켓 |

차량 제어, 나브디, 폰과 콤마의 블루투스 연결은 변경하지 않았다. 아래 메모리 개선은 Rust를 꺼도 유지된다.

- 계기판은 차체 한 장씩 복사하고 즉시 해제한다. 모든 원본 픽셀의 RGB 값이 같은 차량 종류만 8비트 밝기와 8비트 알파로 올린다. 컬러 픽셀이 발견되면 해당 종류 전체를 RGBA로 보존한다. 폰트 텍스처 업로드 후 글리프의 CPU 복사본을 해제하고, 이미지 로딩 직후 한 번만 glibc에 빈 페이지 반환을 요청한다.
- 메인 UI는 기기에 맞는 레이아웃만 불러오고, 글자 지원 여부를 유니코드 코드포인트당 한 비트로 기록한다. 웹 설정은 필터링 후 남은 메뉴만 새로 만든다.

## 빌드와 선택

저장소 루트에서 WIP-FR의 Python 3.12 환경을 사용한다. 빌드 검증에는 Python 3.12.13, Rust 1.100.1, `uv.lock`의 `comma-deps-raylib 6.0.0.1.post103`을 사용했다.

```sh
python3 rust/visuals/build.py
python3 -c 'from openpilot.common.visuals import native_visuals as load; print({k: bool(load(k)) for k in ("cluster", "ui", "web")})'
```

현재 호스트용 결과는 `openpilot/common/_carrot_visuals.so`에 원자적으로 교체된다. 이 파일은 Git에 포함되지 않으며, 있으면 가장 먼저 쓴다.

기기용 ARM64 빌드는 `openpilot/common/prebuilt/aarch64/_carrot_visuals.so`로 Git에 포함한다. 추적되는 파일이라 업데이트의 `git clean`에도 남는다. ARM64 Linux에서 로컬 빌드가 없거나 ABI가 다를 때 쓴다. 시작할 때 프로세스마다 로그에 `rustVisuals` 한 줄(`component`, `active`, `detail`)을 남기므로, 꺼졌다면 이유를 여기서 확인한다.

Linux ARM64 교차 빌드에는 `cargo-zigbuild`와 `zig`가 PATH에 있어야 한다. 각각 0.25.0과 0.13.0으로 검증했다.

```sh
rustup target add aarch64-unknown-linux-gnu
python3 rust/visuals/build.py --arm64
```

이 명령은 glibc 2.31을 대상으로 빌드하고 `rust/visuals/target/aarch64-unknown-linux-gnu/stage/openpilot/common/_carrot_visuals.so`에 둔다. 호스트용 파일을 덮어쓰거나 기기로 전송하지 않는다. 의존성을 미리 받아 두면 두 빌드 모두 `--offline`을 지원한다. Rust 소스나 `Cargo.lock`을 바꾸면 `--arm64 --install-prebuilt`로 포함된 빌드와 `manifest.json`도 새로 만들어 같이 커밋한다. 빠뜨리면 `test_prebuilt.py`가 실패한다. 함수 서명을 바꾸면 `lib.rs`와 `visuals.py`의 ABI 번호를 같이 올린다. 실행 시 Cargo와 Zig는 필요 없다.

환경 변수 `CARROT_RUST_VISUALS`의 기본값은 `all`이다. `0`은 모든 Rust 연산을 끄고, `cluster,ui`는 두 표시 경로만 켠다. 프로세스를 시작하기 전에 설정한다. 이미 실행 중이면 환경을 상속하는 상위 프로세스부터 다시 시작해야 한다.

모듈이 없거나 로드할 수 없거나 ABI가 다르면 기존 경로를 사용한다. 계기판은 현재 렌더링 스레드에서 열린 pyray 라이브러리와 함수 서명을 확인한다. 중복·역순·비정상 경로 표본은 NumPy로, 특수 자료형이 있는 응답은 기존 직렬화로 처리한다. 웹 응답의 공백과 유니코드 이스케이프는 달라질 수 있다.

## 재현

기존 WIP-FR Python 의존성과 네이티브 모듈을 먼저 준비한다. 아래 비교는 `params_pyx`, `ipc_pyx`, `_draw_native`가 있는 환경에서 했다. 숨은 창을 여는 테스트에는 그래픽 환경이 필요하다.

```sh
export PYTHONPATH="$PWD:$PWD/openpilot:$PWD/openpilot/selfdrive/carrot/cluster:${PYTHONPATH:-}"
export CARROT_RUST_VISUALS=all
CLUSTER_RENDER_TESTS=1 python3 -m pytest -o addopts='' --noconftest -q rust/visuals/test_visuals.py
python3 rust/visuals/benchmark.py --gl
```

비교 테스트는 400개 경로, 콤마4 점선 투영 128건, 계기판 장면 18개의 정점과 색상, 화면 픽셀, 이미지 배치, 웹 응답과 예외 처리를 확인한다. 모듈이 없으면 비교 테스트가 건너뛰어지므로 로드 여부와 통과 개수를 확인한다. 그래픽 환경이 없으면 `CLUSTER_RENDER_TESTS=1`과 `--gl`을 생략한다.

## 콤마4 실기 비교

오프로드에서 저장된 주행 기록을 재생했다. 표는 `b66785fe` 기준판과 Rust·메모리 개선을 함께 적용한 버전의 각 4회 중앙값이다. CPU 시간은 시험 프로세스 전체, 메모리는 각 시험 종료 시점의 `/proc/self/smaps` PSS다. 서로 다른 프로세스의 측정값을 더해 기기 전체 절감량으로 환산하지 않는다.

| 구간 | 기존 CPU 시간 | 개선 후 CPU 시간 | 기존 PSS | 개선 후 PSS |
| --- | ---: | ---: | ---: | ---: |
| 계기판 모드 3, 2배 해상도, 한 프레임 | 35.65 ms | 14.08 ms | 168.9 MiB | 115.7 MiB |
| 콤마4 메인 UI 모델 좌표 갱신 한 번 | 1.675 ms | 0.989 ms | 50.7 MiB | 52.4 MiB |
| 설정 목록 조회 응답 한 건 | 13.88 ms | 5.98 ms | 48.7 MiB | 50.1 MiB |
| 실시간 상태 조회 응답 한 건 | 0.476 ms | 0.085 ms | 48.3 MiB | 49.7 MiB |

계기판은 CPU 4, UI는 CPU 6에서 20 Hz로 각 120프레임씩 측정했다. 계기판은 단일 코어 기준 71.3%에서 28.2%로 감소했다. RGBA 읽기까지 포함했고 인코딩과 USB 전송은 제외했다. 메인 UI 시험은 저장된 모델 표본과 고정 투영 행렬로 좌표 계산만 반복했다. 웹은 CPU 2에서 기기 설정과 고정한 오프로드 응답으로 핸들러만 측정했다. 압축과 네트워크는 제외했다.

계기판에서 GPU 드라이버의 프로세스 매핑은 약 84.7→52.1 MiB였다. PSS와 일부 겹쳐 따로 합산하지 않는다. 메모리 변경 전 Rust만 적용한 단계에서는 PSS가 157.9 MiB였고 같은 코드에서 Rust를 끄면 157.8 MiB였다. 계기판 메모리 절감의 주요 원인은 이미지·폰트 관리다.

메인 UI의 레이아웃 불러오기와 실제 글꼴 세 개의 문자 지원 표를 따로 비교하면 개선 전후 저장 공간이 약 1.93 MB에서 28 KB로 줄었다. 두 번씩 새 프로세스로 시험한 해당 구간의 PSS는 51.7→48.6 MiB였다. UI 모델 좌표 계산만 시험한 위 표에는 이 과정이 빠져 있다.

계기판 156프레임 중 58장은 동일했다. 나머지 장면에서 주변 차량 영역의 색상 차이는 채널당 최대 2/255, 한 프레임에서 최대 336픽셀이었다. UI의 투영 좌표와 웹 응답의 JSON 값은 일치했다. 실제 패널, 주행 중 발열과 전체 시스템 여유 메모리는 별도 검증 대상이다.

## 초기 Rust 버전의 Mac ARM64 측정

합성 입력으로 기존 경로와 가속 경로를 번갈아 실행했다. 워밍업 후 9개 묶음의 호출당 스레드 CPU 시간 중앙값이다. 기존 Cython 모듈은 양쪽에서 켰다.

| 측정 구간 | 기존 | 적용 후 |
| --- | ---: | ---: |
| 외장 계기판 모드 3 한 프레임, 1920×480, 2배 렌더링과 RGBA 읽기 포함 | 6.786 ms | 3.850 ms |
| 계기판 도로·차선·전조등만 그리기 | 3.660 ms | 0.209 ms |
| 메인 UI 경로 34점 보간 | 7.88 µs | 1.80 µs |
| 콤마4 점선 한 줄 분할·투영 | 78.75 µs | 27.27 µs |
| 당근 설정 카탈로그 JSON 응답 생성 | 1.165 ms | 0.378 ms |
| 합성 경로 250점 정규화와 JSON 응답 생성 | 0.373 ms | 0.029 ms |

모드 3 비교 프레임은 RGBA 바이트가 일치했다. 화면 인코딩·USB 전송, HTTP 통신과 압축, 기기 전체 CPU 점유율, 실주행 프레임률은 측정에 포함하지 않았다. 도로 그리기는 전체 프레임에 이미 포함되므로 시간을 더하지 않는다.

### 이미지 로딩 중 최대 메모리

차량·보행자 이미지 369장을 모두 로딩하는 새 프로세스를 각 20번씩 실행했다. 프로세스 최대 RSS 중앙값은 279.5 MiB에서 269.4 MiB로 줄었다. 실행별 범위는 기존 266.3~287.6 MiB, 적용 후 262.7~273.1 MiB였다. 이 비교에는 이미지 로딩 순서 변경도 포함된다. 주행 중 상주 메모리와 GPU 메모리에 같은 절감량을 적용할 수 없다.

```sh
baseline=$(mktemp -d)
git show b66785fe:openpilot/selfdrive/carrot/cluster/cluster_layout2_draw.py > "$baseline/cluster_layout2_draw.py"
PYTHONPATH="$baseline:$PYTHONPATH" python3 rust/visuals/atlas_peak.py
python3 rust/visuals/atlas_peak.py
```

이 Mac 결과는 초기 Rust 커밋 `46a4277e`에서 측정했다. 현재 버전의 밝기·알파 텍스처 변경은 이 수치에 포함되지 않는다.
