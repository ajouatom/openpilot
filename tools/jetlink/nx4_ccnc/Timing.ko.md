# 투싼 NX4 Jetlink 지연 기록

일반 ONNX가 꺼져 있어도 동작한다. CCNC 차선 분류는 별도 설정으로 동작하므로 보조 응답이 있었다는 사실만으로 지연 원인을 판정하지 않는다. 경고와 모델 전환 기준, USB 패킷, 모델 입력·출력은 유지한다.

## 콤마4

주차 후 당근웹의 **도구 → Git Commands → git pull**로 이 버전의 콤마4 패키지를 적용하면 USB 주행 요청을 계측한다. 젯슨을 업데이트하지 않아도 콤마4 쪽은 기록된다. 매초 USB 왕복이 가장 긴 표본이 `runtimeTiming`의 `jetlinkd` → `peak_sample.context`에 남는다. 통신 담당 프로세스에서 50ms 이상 걸린 요청과 실패는 별도 `jetlinkUsbFrame` 이벤트에도 기록한다. 화면 지연 시간은 영상 준비 등도 포함하므로 이 이벤트 수와 경고 횟수는 다를 수 있다. 모델 전환이나 로그 큐 포화 시 일부 표본은 빠질 수 있다.

주요 항목은 `frame_id`, `wire_seq`, `usb`다. 최초·최종 쓰기 호출과 반환, 응답 첫 청크·완료 시각, 재시도, 부분 쓰기, CPU 사용 시간과 실행 대기를 기록한다. 별도 리더가 송신 함수 복귀보다 먼저 응답을 수신할 수도 있다. 커널 스케줄 통계를 읽지 못한 값은 미측정으로 처리한다. `read_pending_retries`는 특정 응답에 귀속되지 않은 재시도다. 보조 응답 건수와 처리 시간은 `aux_messages`, `aux_dispatch_us`다. 추가로 콤마4의 `/dev/shm/carrot-jetlink-owner-diagnostics.jsonl`을 사용할 수 있다.

## 젯슨 설치 자료 준비

**콤마4 Git Pull은 젯슨 서버를 갱신하지 않는다.** 릴리스의 별도 `jetson-timing-tools.tar.gz`는 검사·준비 도구다. 대상은 NX4 CCNC 서버와 `n16-wip-abbe9fa5` 런타임이다. 공개 파일에 실차 로그, 모델, 장치 식별자와 엔진은 포함하지 않는다.

1. 활성 릴리스를 읽기 전용으로 확인한다. PC에서 같은 구조의 별도 사본을 준비한다. `tools/jetlink/{server,host_reader,host_usb}.py`와 `n16-wip-abbe9fa5/jetlink/server/{session,backends/trt/engine,backends/trt/cudart}.py`가 필요하다.
2. 배포 자료를 푼 위치에서 아래 명령을 실행한다. 마지막 인자는 원본 밖의 새 디렉터리다. 서버와 관련 소스 해시가 일치해야 한다. `--reference`는 저장소 모의 시험 전용이다.

```sh
python3 -B tools/jetlink/nx4_ccnc/prepare_timing.py ./nx4-copy ./timing-overlay
```

3. 결과물은 변경 파일 4개와 `timing-manifest.json`이다. 원본과 변경 파일의 SHA-256을 기록한다. 새로운 별도 릴리스 사본에만 동일 상대경로로 합치고 임포트와 모의 추론을 확인한다. 운영 중인 서버에 덮어쓰거나 보호 영역을 쓰기 모드로 바꾸지 않는다. 실제 기기 적용은 별도 승인 후 주차 상태에서 기존 릴리스 복귀 경로를 보존하고 진행한다.
4. 적용한 젯슨에서는 기본으로 진단을 활성화한다. `JETLINK_TIMING=0`은 진단을, `JETLINK_TIMING_CUDA=0`은 추가 CUDA 이벤트만 끈다. 환경변수는 서비스 시작 시 읽는다. 이상이 있으면 기존 검증된 릴리스로 복귀한다.

젯슨은 비동기 작업자가 `/dev/shm/jetlink-timing-<서비스 UID>.jsonl`과 직전 파일 `.1`에 각 12 MiB까지 기록한다. 전원 종료 전에 두 파일을 수집한다. 기록이 밀리면 최대 64개 큐에서 추가 표본을 생략하고 `dropped`로 누락을 알린다. 송수신 내용, 영상, 위치는 저장하지 않는다. 첫 수신은 USB 읽기 함수가 첫 데이터를 반환한 시각이다. 하드웨어가 첫 바이트를 받은 정확한 시각은 알 수 없다.

## 같은 연결에서 기록한 자료 비교

PC의 전체 저장소와 Python 3.12, pycapnp, zstandard를 사용한다. 원본 rlog는 읽기 전용으로 보관한다. 아래 예의 젯슨 파일은 한 연결에 해당하는 부분만 시간순으로 모은다.

```sh
python3 -B tools/jetlink/extract_latency.py /path/to/rlog.zst > c4.jsonl
python3 -B tools/jetlink/compare_latency.py c4.jsonl jetson.jsonl > paired.jsonl
```

- 같은 프레임 번호와 USB 순번만 묶는다. 중복 충돌은 `ambiguous`, 부분 기록은 `partial`이다. 서로 다른 세션에서 같은 번호가 재사용되면 구분할 수 없으므로 세션을 섞지 않는다. 젯슨은 모든 정상 요청을 기록하고 콤마4는 선별 기록하므로 `missing_c4`가 흔하다. 이전 콤마4 기록에 순번이 없으면 억지로 연결하지 않는다.
- `_ns`는 나노초, `_us`는 마이크로초다. 각 장치의 단조 시계로 구간을 계산한다. `roundtrip_residual_ns`는 콤마4 요청부터 응답 완료까지에서 젯슨 첫 수신부터 응답 전송 시작까지를 뺀 값이다. 이 값에는 전송과 양쪽 대기가 섞여 있어 편도 전송 시간으로 해석할 수 없다.
- 젯슨 수신 대기와 락 획득, 실행 제출과 동기화, 출력 변환·유한값 확인·상태 갱신, 응답 쓰기를 비교한다. `cuda_elapsed_us`는 복사를 포함한 CUDA 스트림 측정값이다. GPU 커널만의 시간이 아니다. 별도의 동기화를 추가하지 않으며 완료되지 않은 이벤트는 생략한다. 실행 대기 시간이 증가해도 다른 프로세스 중 무엇이 원인인지는 추가 확인이 필요하다.
