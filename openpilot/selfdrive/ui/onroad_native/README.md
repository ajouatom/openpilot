# 네이티브 온로드 화면

주행 화면만 Rust로 다시 그립니다. 홈, 설정, 사이드바에서 여는 화면은 기존 UI(raylib)가 그대로 맡습니다. **기본값은 꺼짐**이고, 꺼져 있으면 이 폴더의 어떤 것도 빌드하거나 읽지 않습니다.

아직 C3에서 확인하지 않았습니다. PC와 GitHub(x86, ARM)에서만 시험했습니다.

## 켜고 끄기
부팅할 때 자동으로 빌드하지 않으므로 라이브러리를 먼저 준비합니다. 모두 **주차 중에** `/data/openpilot`에서 실행합니다.

```bash
# 1. 기기에서 빌드 (인터넷이 필요 없음)
third_party/rust/build.sh openpilot/selfdrive/ui/onroad_native libcarrot_onroad.so
python3 openpilot/selfdrive/ui/onroad_native/tools/input_hash.py write /data/carrot_rust/out/onroad_native

# 2. 켜기 (끄려면 1 대신 0)
python3 -c "from openpilot.common.params import Params; Params().put_int('CarrotUiRenderer', 1)"

# 3. 적용. UI가 잠깐 꺼졌다가 다시 뜸
pkill -f selfdrive.ui.ui
```

기기에서 빌드하는 대신 GitHub `Onroad UI` 작업의 `onroad-native-aarch64` 결과를 `/data/carrot_rust/out/onroad_native`에 풀어도 됩니다. 지금 코드로 만든 파일이 아니면 읽지 않습니다.

켰는데 기존 화면이 나오면 로그의 `onroad renderer` 줄에 까닭이 있습니다. 한 번 실패하면 그 부팅 동안, 세 부팅을 이어서 실패하면 계속 기존 화면을 씁니다. 켜기 명령을 다시 실행하면 처음부터 시도합니다.

| 환경 변수 | 뜻 |
|---|---|
| `CARROT_UI_RENDERER=legacy\|native` | 설정보다 먼저 봄 |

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
| `raster` | `scene`을 GLES 3으로 그림. CPU 판은 비교와 예비용 |
| `app` | 그리는 스레드와 C API(`include/carrot_onroad.h`) |
| `replay` | 주행 기록을 그림으로 만드는 PC 도구 |

아래 crate는 위 crate를 모릅니다. `unsafe`는 `platform`, `ingest`, `raster`, `app`에만 둡니다. 둘 다 시험이 검사합니다.

기존 UI와 만나는 곳은 `selfdrive/ui/`의 `renderer_select.py`(고르기), `native_host.py`(넘기고 받기), `native_display.py`(화면 되돌리기)입니다.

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

`tokens.rs`와 `vendor/`는 직접 고치지 않습니다. 주행 영상, 위치, 차량 정보는 저장소에 넣지 않습니다.
