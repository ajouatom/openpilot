# 네이티브 온로드 화면

주행 화면만 Rust로 다시 그립니다. 홈, 설정, 사이드바에서 여는 화면은 기존 UI(raylib)가 그대로 맡습니다. **모던이 기본값**입니다. 레거시를 선택하면 이 폴더의 라이브러리를 읽지 않습니다.

C4에서 주차 상태로 확인했습니다. C3 실기 검증은 아직 하지 않았습니다. 처음에는 **주차한 채로** 화면, 경고, 터치를 먼저 봅니다.

## 켜고 끄기
**주차 중에** `/data/openpilot`에서 실행합니다.

```bash
# 켜기 (다시 끄려면 1 대신 0)
python3 -c "from openpilot.common.params import Params; Params().put_int('CarrotUiRenderer', 1)"

# 적용. UI가 잠깐 꺼졌다가 다시 뜸
pkill -f selfdrive.ui.ui
```

`prebuilt/aarch64`의 완성 파일을 씁니다. GitHub `Onroad UI` 작업이 만든 `onroad-native-aarch64` 그대로입니다. 코드가 먼저 올라와 완성 파일이 그보다 옛것이면, **부팅할 때 기기가 직접 빌드**합니다([`onroad_build.py`](../onroad_build.py), C++ 빌드 다음). Rust는 처음 한 번 약 100 MB를 받습니다([`third_party/rust`](../../../../third_party/rust/README.md)). 인터넷이 없거나 빌드가 실패하면 **옛 완성 파일로 모던 화면을 그리고** 다음 부팅에 다시 시도합니다. C API(`ABI`), 라이브러리를 부르는 `native_host.py`·`native_recorder.py`, msgq·VisionIPC 코드가 바뀌었거나 그림 파일이 없어졌으면 읽지 않고 기존 화면으로 갑니다. 메시지 정의(`log.capnp`, `car.capnp` 등)는 항목이 늘어난 것까지는 괜찮고, 화면이 읽는 항목이 바뀌거나 없어지면 읽지 않습니다. 개발용 ARM64 빌드는 지정된 Rust 도구가 설치된 환경에서 실행합니다.

```bash
cd openpilot/selfdrive/ui/onroad_native
CARROT_ONROAD_PC=0 cargo build --release --locked --offline
python3 tools/input_hash.py write target/release
```

켰는데 기존 화면이 나오면 로그의 `onroad renderer` 줄에 까닭이 있습니다. 모던 화면이 실패하면 그 부팅 동안은 기존 화면을 씁니다. 같은 커밋에서 세 부팅 연속으로 실패하면 새 커밋으로 업데이트하거나 켜기 명령을 다시 실행할 때까지 기존 화면을 씁니다. 화면을 그리기 시작하고 5분 안에 정상 종료 기록 없이 부팅이 바뀌면 같은 커밋에서 다음 부팅 한 번만 기존 화면을 씁니다. 이 경우는 실패 횟수에 넣지 않습니다.

| 환경 변수 | 뜻 |
|---|---|
| `CARROT_UI_RENDERER=legacy\|native` | 설정보다 먼저 봄 |
| `CARROT_UI_FOLLOW=camera\|model` | 한 장을 그릴 때. `model`(기본값)은 주행 모델이 끝나면 모델이 본 장면에 그림, `camera`는 카메라 장면이 오면 바로 그리고 선을 차가 움직인 만큼 옮김. 화면이 빨라지지만 GPU 를 먼저 써서 주행 모델이 조금 늦어짐 |

## 한 프레임
```text
메시지·카메라·파일 → UiSnapshot → 배치 → Scene → GPU → 화면
     ingest            model     components  scene  raster  platform
```

| crate | 하는 일 |
|---|---|
| `platform` | DRM, EGL, 터치, 패널 색 보정 |
| `ingest` | msgq·VisionIPC 받기, 해석, 오래된 값 거르기 |
| `model` | 화면에 필요한 값만 모은 `UiSnapshot` |
| `components` | 화면 요소. 요소마다 파일 하나, `resolve`(무엇을)와 `draw`(어떻게) |
| `scene` | 그림 목록, 글자 배치, 도로 투영 |
| `raster` | `scene`을 GLES 3으로 그림. 브라우저에서는 WebGL2. CPU 판은 비교와 예비용 |
| `webgl` | 브라우저의 WebGL2를 `glow`와 같은 모양으로 부름. 다른 곳에서는 비어 있음 |
| `recorder` | 녹화 프로세스. 화면에서 받은 그림을 하드웨어로 압축해 mp4로 적음 |
| `app` | 그리는 스레드와 C API(`include/carrot_onroad.h`) |
| `replay` | 주행 기록을 그림으로 만드는 PC 도구 |

카메라 장면이 오면 바로 그립니다. 주행 모델은 그 장면을 약 35ms 뒤에 읽어 내므로, 이때 가진 선은 앞 장면에서 본 것입니다. `ingest`가 두 장면 사이에 차가 움직인 만큼 선을 옮기고, `platform`이 장면마다 화면에 머무는 시간을 50ms로 맞춥니다(일찍 온 그림을 길어도 17ms 붙듦).

아래 crate는 위 crate를 모릅니다. `unsafe`는 `platform`, `ingest`, `raster`, `webgl`, `recorder`, `app`에만 둡니다. 둘 다 시험이 검사합니다.

그릴 면이 기기 화면(2160×1080, 536×240)과 크기가 다르면 `Scene::enlarge`와 `Stage::enlarged`에 배율을 줍니다. 다 그린 그림을 늘이지 않고 그 크기로 다시 담고 구워 또렷합니다. Carrot Web의 [당근 비전](../../carrot/vision/README.md)이 이렇게 씁니다.

기존 UI와 만나는 곳은 `selfdrive/ui/`의 `renderer_select.py`(고르기), `native_host.py`(넘기고 받기), `native_display.py`(화면 되돌리기)입니다.

## 화면 녹화
```text
화면에 나간 그림 → GPU가 줄여서 NV12로 → 다음 장면 때 공유 메모리로 → 녹화 프로세스 → 압축 칩 → 1분짜리 mp4
```

녹화 버튼과 Carrot Web은 그대로 쓰고, 네이티브가 그리는 동안에만 `native_recorder.py`가 기존 녹화를 대신합니다. 파일은 `/data/media/0/videos`에 C3 1440×720, C4 1072×480으로 생깁니다. 그리는 스레드는 GPU도 녹화도 기다리지 않고, 늦으면 영상에서 그 장만 빠집니다. 장마다 화면에 나간 시각을 적어 배속은 늘 1배입니다. 녹화 프로세스는 녹화할 때만 뜨고 작은 코어에서 가장 낮은 우선순위로 돕니다. 실패해도 녹화만 꺼집니다.

기기에서 아직 확인하지 않았습니다. 남은 공간이 2GB보다 적으면 녹화하지 않습니다. 까닭은 로그의 `screen recorder` 줄에 있습니다.

## 고치고 시험하기
리눅스(WSL 포함)에서 `capnproto`, `clang`, `ffmpeg`, Mesa EGL·GLES가 필요합니다.

```bash
cargo fmt --all && cargo clippy --workspace --all-targets -- -D warnings && cargo test --workspace

# 주행 기록(rlog.zst + video.mp4)을 5초마다 그림으로. GPU와 CPU 결과도 견줌
cargo run --release -p replay -- run <기록 폴더> --out <폴더> --compare
```

| 바꾼 것 | 다시 할 일 |
|---|---|
| [디자인 시스템](https://github.com/jominki354/CarrotPilot_hmi_design_system) 토큰 | `tools/tokens.py import <폴더>` 뒤 `generate` |
| `Cargo.lock` | `tools/vendor.py` |
| `crates`, `assets`, `Cargo.*`, `msgq`, 화면이 읽는 메시지 항목(늘어난 것은 빼고) | GitHub 작업이 끝난 뒤 `onroad-native-aarch64`를 `prebuilt/aarch64`에 넣기 |

`tokens.rs`와 `vendor/`는 직접 고치지 않습니다. 주행 영상, 위치, 차량 정보는 저장소에 넣지 않습니다.
