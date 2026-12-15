# 투싼 NX4 순정 내비 오프라인 검증

Python 3.10 이상 표준 라이브러리로 실행한다. 아카이브 경로는 실행 인자로 전달하며 결과는 그 아래 `offline26-revised/`에 쓴다. 출력 폴더명은 `--output-name`으로 지정할 수 있다.

```bash
python3 -B tools/nx4_validation/validate.py /path/to/archive --focus-segments 0 1 2
python3 -B -m unittest discover -s tools/nx4_validation -v
```

`--focus-segments`는 보고서 표에만 적용된다. CSV와 JSON은 전체 입력을 집계한다.

## 파일과 판정

| 항목 | 입력과 결과 |
|---|---|
| 21 | `can/bus0_can.csv.gz`의 4B9 원시 페이로드와 `control.csv`를 사용한다. `21-route-frames.csv`는 FF·길이 오류·무효 상태·선택·비선택·리셋을 구별한다. `21-route-expiries.csv`는 2초 곡선 경로와 45초 선택 path의 갱신 누락 경계와 상태 3 관측 근거를 기록한다. `21-selected-burst-gaps.csv`는 다음 버스트까지의 간격과 아카이브 끝 경계를 담고 `21-route-resets.csv`는 reset 수신 후 route 1 복귀 시차를 기록한다. `21-turn-clocks.csv`는 A9 첫 수신 점의 독립 45초 경계, 마지막 동일 stamp 표본, 속도 적분 또는 `vnavi26-v0/point_lifetime.csv`에서 얻은 잔여 거리와 근거를 기록한다. |
| 22 | `22-class3-runs.csv`는 4A3 등급 3의 연속 구간과 Frwinfo, 4DC 수신, `motion/geometry_kst.csv` 곡선, 전방 영상 수록 여부를 기록한다. 영상 파일의 수록은 도로 유형의 판독 증거와 별개다. |
| 23 | `23-4dc-arrivals.csv`는 PROSHORT를 해석해 선택 path 연계, 동일 seg·offset·±250ms의 4BF 후보, 수신 후 거리 적분으로 추정한 도달, 도달 yaw 및 ±3초 피크를 남긴다. 속도 표본이 유효하지 않거나 0.5초 넘게 끊기면 적분을 잇지 않는다. 4B0·2A3는 bus 0 집계와 `can/summary.json` 전체 스트림 집계를 각각 기록한다. `23-paired-passages.csv`는 같은 site·approach의 라벨 진출·본선 주행별 4DC 비교를 기록한다. |
| 24 | `24-stock-candidate-frames.csv`는 4BF 코드와 A9 원시 조건을 기록한다. `24-decision-trace.csv`는 4B9와 CAR 후보, 개별 후보 조건, 외부 안내 및 운전자 개입, 지도 발행 및 제한된 stockJunction 표본, 실제 속도 출처를 같은 시간축에 보존한다. CAN valid/gear, 정확한 ATC 입력, 전체 속도 후보 점수와 런타임 선택 사유는 미확인이다. |
| 25 | `25-stock-selections.csv`는 `sources.tsv` 전수에서 순정 곡선·회전·램프 출처의 발행을 보존한다. `25-virtual-comparison.csv`는 `motion/decelerations_kst.csv`의 감속과 `motion/geometry_kst.csv`의 곡선·고속 직선 후보를 비교한다. |
| 26-7 | `26-7-video.csv`는 표시 후보를 세션·후보 시각·방향으로 묶어 라벨 평가와 독립 재생 판정, 근거, 최초 판정 시각을 기록한다. 외부 안내 부재를 신선한 토픽에서 확인하지 못했거나 후보의 라벨이 상충하면 미확인이다. OEM 분기와 영상의 출처 파일과 해시를 확인해야 판정이 가능하다. |

25번은 시작 15초 전부터 구간 끝까지 기록된 표본을 비교한다. Vision은 `vturn`이 실제 출처이며 vision 상한과 cruiseTarget 모두 운전자 설정속도보다 1km/h 이상 낮아진 첫 표본을 사용한다. 기록 OEM 상한은 곡선 허용 상태와 함께 발행된 표시 속도가 cruiseTarget보다 1km/h 이상 낮은 첫 표본이다. 외부 안내 관측이 불충분해도 가상 비교를 유지하며 가정을 CSV에 표기한다. 4DC 기하 후보는 1.9m/s² 횡가속에 대응하는 목표속도(5–250km/h)와 1.2m/s² 감속을 가정한다. 도달 추정이 비교 창의 ±3초 안에 든 4DC 수신을 사후 대응시키고 수신 시점부터 가상 상한을 계산한다. 카메라·구간단속·방지턱 표본의 `xSpdType`과 `xSpdDist`는 carrotMan 발행값이다. 분류 근거는 `serv/projection.rs`의 `update_sdi`, `wire.rs`의 발행 코드와 `serv/tick.rs`의 속도 출처다. 가상 상한과 감속도는 기록 궤적 위의 비교값이다. 반복 프레임, 겹친 이벤트 창과 라벨 건수는 독립 주행 횟수로 환산할 수 없다.

## 선택 입력

```bash
python3 -B tools/nx4_validation/validate.py /path/to/archive \
  --labels /path/to/video-labels.csv \
  --branch-references /path/to/oem-branches.csv
```

라벨은 아래 헤더의 CSV를 사용한다.

```csv
start_mono_ns,end_mono_ns,site_id,approach_id,branch_id,direction,outcome,actual_branch_id,actual_outcome,method,nav_inputs,nav_invariant,clear,continuous,lane_reachable,evidence_ref,evidence_source,evidence_path,evidence_sha256,video_path,video_sha256
```

- 단조 시각 범위에 판정 가능한 접근 표본을 포함한다. `site_id`와 `approach_id`는 같은 분기 및 진입로를 반복 통과한 주행에 공통으로 부여한다. 상·하부 도로나 평행도로는 분리한다. 23번에 개별 통과를 제공할 때는 실제 통과 시점도 창에 포함한다.
- `branch_id`, `direction`, `outcome`은 영상이 식별한 후보 분기다. `actual_branch_id`, `actual_outcome`은 관측한 실제 통과다. 방향은 `left/right/straight/unknown`, 결과는 `exit/mainline/merge/turn/unknown`이다. 실제 통과가 미확인이면 `unknown`을 기록한다.
- `method=manual_video`는 영상만 본 수동 라벨이다. `evidence_source=road_camera`와 원본 영상의 `evidence_path`, `evidence_sha256`을 기록한다.
- `method=video_only`는 영상 전용 재생 라벨이다. `evidence_source=raw_road_camera_replay`를 사용하고 재생 JSON의 경로와 SHA-256을 `evidence_*`에, 원본 영상의 경로와 SHA-256을 `video_*`에 기록한다. `nav_inputs=false`와 `nav_invariant=true`를 입력한다.
- 재생 JSON은 `input_source="raw_road_camera"`, `logged_model_used=false`, `nav_off`와 `nav_changed`를 포함한다. 두 결과에 같은 `initial_state_sha256`, `video_sha256`, `start_mono_ns`, `end_mono_ns` 및 `decision`(branch_id, direction, outcome, lane_reachable)을 기록한다. `nav_off.nav_inputs=false`와 `nav_changed.nav_inputs=true`로 안내 변경 대조를 표시한다. 기록된 modelV2·desire는 독립 영상 근거에서 제외한다.
- `clear`, `continuous`, `lane_reachable`은 가림·시간 연속성·차로 접근 가능성을 확인한 뒤 `true/false`로 기입한다. 확인할 수 없는 값은 비워 둔다. 같은 방향이라도 같은 지점과 연결 차로가 확인되어야 일치로 기록된다. `evidence_ref`에는 판정 근거를 확인할 수 있는 패스·프레임 참조를 둔다.

26-7에서 순정 후보와 영상 분기를 대조할 때는 별도 CSV로 순정 후보의 분기 참조를 제공한다.

```csv
session,candidate_mono_ns,site_id,approach_id,branch_id,evidence_ref,evidence_source,evidence_path,evidence_sha256
```

`session`, `candidate_mono_ns`는 `26-7-video.csv`에서 확인한다. 순정 쪽 `branch_id`와 같은 접근로를 확인한 별도 증거를 `oem_branch_survey` 또는 `oem_branch_map_replay` 출처로 제공한다. 증거 경로는 각 CSV의 부모 폴더 기준 또는 절대 경로로 입력한다. 수동 라벨에서 일치해도 독립 재생 열은 미확인이다. 오일치와 누락률의 분모가 없는 경우에는 집계에 null을 기록한다.

라벨, 순정 분기 참조, 실행 CSV/JSON 및 보고서는 아카이브에 보관한다. 이 도구는 로컬 파일만 읽고 쓰며 차량 메시지 발행, 제어, 모델 입력 및 장치 연동 경로가 없다.

## 26-7 블라인드 영상 시간 대조

`blind_video.py`는 `blind26/labels.csv`, `blind26/hashes.sha256`과 원본 비압축 TAR를 사용한다. Python에 `pycapnp`와 `zstandard`가 필요하며 FFmpeg 경로는 `--ffmpeg`로 지정할 수 있다. `LABELS_SHA256`에는 블라인드 판독에서 전달받은 CSV 해시를 넣는다.

```bash
python3 -B tools/nx4_validation/blind_video.py /path/to/archive \
  --source-tar /path/to/source.tar --labels-sha256 "$LABELS_SHA256"
```

전방·광각 `EncodeIdx.segmentId`를 디코딩된 영상의 표시 순서에 맞추고, 대응 시각에는 실제 `timestampEof`를 쓴다. 두 카메라의 프레임과 촬영·로그 시각을 각각 기록한다. 후보 시각은 첫 관측 세그먼트에서 조회한다. 각 조회 시각 이전의 촬영 완료 프레임을 최대 75ms까지 사용하며, 양쪽 카메라가 같은 단일 라벨에 들어갈 때 관찰값을 붙인다. 경계에 라벨이 겹치면 두 참조와 미확인 상태를 남긴다.

- `offline26-blind/blind-intervals.csv`에는 블라인드 구간의 시작·끝·대표 프레임과 원본 영상 해시가 들어간다.
- `offline26-blind/blind-evidence-frames.csv`에는 재검산한 근거 프레임의 YUV420P 해시와 rlog 시각이 들어간다. `summary.json`에는 입력 파일 해시와 검증 건수가 들어간다.
- `offline26-blind/26-7-video.csv`는 기존 후보 행과 판정 열을 그대로 보존한다. 후보 시각 및 최초·최종 관측에 도로 구조 방향과 실제 차량 거동을 추가한다. 외부 상태 확인, 동일 OEM 분기 식별, 선행 영상 판단 및 독립 재생 판정은 기존 근거 요건을 적용한다.
