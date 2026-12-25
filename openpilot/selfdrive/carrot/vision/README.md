# 당근 비전

폰이나 PC의 브라우저에 **기기의 온로드 화면을 그대로** 그립니다. 그리는 코드는 기기와 하나입니다(`selfdrive/ui/onroad_native`). 이 폴더에는 그 화면을 브라우저까지 나르는 것만 있습니다.

```text
[기기] 카메라 → 압축 칩 ─────────┐
       메시지·설정 → UiSnapshot ─┴→ carrot-vision ─(유닉스 소켓)→ carrot-web ─(WebSocket)→ 브라우저
[폰]   영상 + 값(같은 장면 번호) → WASM(components · scene · raster) → WebGL2 캔버스 한 장
```

- 장면과 그 장면에 그릴 값은 **한 묶음**으로 갑니다. 늦어도 함께 늦으므로 어긋나거나 깜박이지 않습니다.
- 카메라나 압축 칩이 없으면 값만 갑니다. 화면은 영상 자리만 비운 채 계속 움직입니다.
- 주행 기록 재생도 같은 길입니다. rlog를 브라우저의 `ingest`가 같은 값으로 바꿉니다.
- 보는 사람이 있을 때만 돕니다. 이 프로세스가 죽어도 주행과 주행 기록에는 영향이 없습니다.

| crate | 하는 일 | 도는 곳 |
|---|---|---|
| `wire` | 장면과 값의 묶음 모양 | 기기, 서버, 브라우저 |
| `device` | 카메라·메시지를 받아 압축하고 내보내는 프로그램 `carrot-vision` | 기기 |
| `web` | 값을 받아 온로드 화면을 그리는 WASM | 브라우저 |
| `replay` | 주행 기록(rlog · qlog)을 같은 값으로 바꾸는 WASM | 브라우저의 기록 작업자 |
| `abi` | 두 WASM 이 자바스크립트와 바이트를 주고받는 자리 | 브라우저 |

## 프로세스와 서버
`carrot-vision --socket <경로> --camera road|driver`. 서버(`carrot-web`)가 소켓을 열어 두고 이 프로그램을 띄웁니다. 보는 사람이 없어지고 잠시 뒤 끕니다(SIGTERM). 소켓이 닫히면 프로그램도 스스로 끝납니다. 오가는 묶음은 `wire::packet`에 있습니다.

## 서버와 브라우저
`GET /api/v1/drive/video`(도로), `GET /api/v1/system/driver-camera/video`(주차 중 운전자 카메라) WebSocket. 글자 메시지는 상태(`RoadVideoEvent`)입니다. 브라우저는 받은 메시지마다 빈 메시지로 답하고, 서버는 답이 밀린 사람에게는 다음 혼자 풀리는 장면까지 건너뜁니다. 숫자는 리틀 엔디언입니다.

| 첫 바이트 | 내용 |
|---|---|
| 1 | `[u8 길이][미디어 형식][MP4 초기화]` 새 형식 |
| 2 | `[u32 장면][u8 사실][u32 값 길이][값][MP4 조각]` 장면. 영상 시각은 장면 번호 ÷ 20초 |
| 3 | `[u32 장면][u8 사실][값]` 값만 |

사실의 1은 혼자 풀리는 장면, 2는 광각 카메라입니다. 값은 `wire::encode`가 담은 그대로이며 앞 4바이트가 `wire::SCHEMA`입니다. WASM과 기기 프로그램은 늘 한 꾸러미로 나갑니다.

## 고치고 시험하기
`capnproto`가 필요합니다. 외부 crate는 `onroad_native/vendor`의 것만 씁니다.

```bash
cargo fmt --all && cargo clippy --workspace --all-targets -- -D warnings && cargo test --workspace
cargo build --release -p web -p replay --lib --target wasm32-unknown-unknown
```

웹 빌드(`pnpm run build`)는 이것을 스스로 부릅니다(`webapp/web/scripts/build-vision.mjs`).

- 웹은 늘 C3 배치로 그립니다. 기기보다 좁은 화면은 크기에 맞춰 글자를 키우고 덜 중요한 것부터 뺍니다(`components`의 `layout/spare.rs`).
- 브라우저에는 Pretendard 하나만 보냅니다. 한자가 없어 중국어로 쓰는 웹에서도 화면의 말은 영어입니다.
- 브라우저에서는 충격 안내와 화면 녹화 표시를 빼고, 클러스터에 도로를 내준 때에도 도로를 그립니다.
- qlog에는 모델 결과가 없어 도로 위 선 없이 값만 보입니다.

`onroad_native`의 `UiSnapshot`에 칸이 늘면 `crates/wire/src/values.rs`가 컴파일되지 않습니다. 거기에 같은 칸을 적으면 됩니다.
