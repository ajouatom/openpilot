# NX4 vNAVI 26-9 V0 로컬 재생

주행별로 서로 다른 빈 캐시와 출력 폴더를 사용한다. 같은 주행의 일부만 다시 추출해도 기존 캐시에 남아 있는 다른 세그먼트가 함께 재생된다. 기준 재생은 한 주행을 연속으로 처리하므로 중간에 빠진 세그먼트가 있다면 연속된 구간별로 분리한다. 선택한 yaw 참조에 해당하는 주행이 없으면 해당 참조의 비교 행은 생성되지 않는다.

WSL에서 `pycapnp`와 `zstandard`를 설치한 Python을 사용한다. `extract.py`는 bus 0 CAN, carState, 위치, yaw, 시계 샘플을 캐시에 저장한다. `replay.py`는 캐시에 든 주행의 CAN 통계와 기준 커밋 `13d7c4ce`의 도시 회전 및 웹 선분 재생을 출력한다.

```sh
logs=../local-inputs/example-drive
tiles=../local-inputs/tiles
cache=../local-output/turn-cache
out=../local-output/turn-replay
python3 -B tools/nx4_turn_replay/extract.py "$logs" "$cache" --jobs 2
python3 -B tools/nx4_turn_replay/replay.py "$cache" "$out" --tiles "$tiles"
```

예시 경로는 작업 디렉터리 기준이다. 로그, 타일, 캐시와 결과는 저장소 밖에 둔다. 추출기는 입력 폴더 아래에서 `rlog.zst`, `rlog_<번호>.zst`, `r<번호>.zst`를 찾는다. 여러 주행이 있으면 주행 폴더를 직접 지정하거나 `--route`에 정확한 ID를 전달한다. `<주행>/<경로>--<번호>/rlog.zst` 형식의 ID는 `<주행>/<경로>`이며 나머지 형식은 세그먼트를 묶는 주행 폴더명이다. `--segments 0 1`처럼 재생할 세그먼트를 제한할 수 있다. 추출 실패 후에는 `--missing-only --jobs 1`로 캐시에 빠진 세그먼트를 재시도할 수 있다. 재생은 로컬 타일만 읽는다.

- `summary.json`, `groups.csv`, `repeats.csv`, `bit3_zero.csv`에 원시 프레임 횟수와 시각을 기록한다. 재수신 연결에는 같은 선택 경로, 방향, `max(15m, 0.06×offset)` 조건을 적용한다.
- `point_lifetime.csv`와 `hint_transitions.csv`는 점 만료와 4B9 선택 만료를 구분하고 로그의 carState를 대조한다.
- `display_map.csv`는 웹 경로를 약 2Hz로 재생한다. 직진선 관통은 직전 회전점이 차량 전방에 있고, 직진선의 회전점 접근 오차가 3m 이내이며, 회전점 투영 뒤에 5m를 넘는 선이 있을 때 센다.

Python 재생은 기존 Rust 점·경로 선택과 웹 선분 규칙을 옮겼다. 로그에 기록된 위치와 로컬 타일을 입력으로 쓴다. 실제 mapsd 워커의 메시지 수신 시각과 PNG 게시, 본체 표시, Jetlink 출력은 재생 범위 밖이다.

## 선택 입력으로 yaw 정점 대조

`--yaw-references`에 UTF-8 JSON을 지정하면 대응점이 있는 경우 `yaw_distance.csv`에 원시 offset과 `vEgo`를 yaw 정점까지 적분한 거리를 대조한다. 위치 오차와 정점 정의의 영향이 포함된다. 이 옵션을 생략하면 CAN 통계와 기준 재생을 수행한다. 참조 파일과 결과는 저장소 밖에 보관하고 실행마다 새 출력 폴더를 지정한다.

```sh
python3 -B tools/nx4_turn_replay/replay.py "$cache" ../local-output/yaw-replay \
  --tiles "$tiles" --yaw-references ../local-inputs/example-yaw-references.json
```

다음은 가상 주행 `example-drive`의 참조 형식이다. 각 행의 순서는 offset(m), 방향(1은 좌회전, 2는 우회전), 최초 수신 시각, yaw 정점 시각이다. 시각은 수신일의 KST `HH:MM:SS.mmm` 형식이다. 키에는 캐시의 주행 ID를 사용한다. 기존 형식의 부분 ID는 캐시에서 하나의 주행에만 대응할 때 사용할 수 있다.

```json
{
  "example-drive": [[120, 1, "01:02:03.000", "01:02:03.250"]]
}
```

## 현재 구현 비교

```sh
comparison_cache=../local-output/comparison-cache
python3 -B tools/nx4_turn_replay/extract.py "$logs" "$comparison_cache" --comparison-inputs --jobs 2
python3 -B tools/nx4_turn_replay/compare.py "$comparison_cache" "$out" --tiles "$tiles" \
  --baseline-map "$out/display_map.csv"
```

현재 경로는 pose의 원래 시각, 4B9 선택 시각, card 연결 가능 여부, mapsd 연속성 보류 및 이탈 래치를 사용한다. `current_card_transitions.csv`, `current_point_events.csv`, `current_display_map.csv`에 결과를 저장한다. `current_summary.json`에 비교한 Rust 소스 해시를 남긴다. 기본 주기는 현재 웹 워커와 같은 250ms이며 `--interval-ms 500`으로 기준 재생 주기에 맞출 수 있다.
