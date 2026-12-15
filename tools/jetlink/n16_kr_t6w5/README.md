# Jetson N16 KR T6w5 오프라인 설치

JetLink APK `.87`에 대응하는 `n16-kr-t6w5` 모델의 로컬 ONNX를 사용한다. 모델 파일은 817,151,022바이트이고 SHA-256은 `2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a`이다. [spec.json](spec.json)은 원본 ONNX에서 추출한 계약이다. 출력은 18,597개 `float32` 값이며 그중 `noo_aux`는 `[18580, 18597)`이다. 순환 상태는 5쌍이고, 그래프가 두 카메라의 이미지 큐를 읽는 간격은 4프레임이다.

## 모델 확인 및 엔진 생성

로컬 원본은 표준 Python으로 확인할 수 있다.

```sh
python3 engine.py verify /path/to/n16_t6w5_noo2.onnx
```

엔진 생성과 등록은 주차 상태의 Orin Jetson에서 `carrot-jetlink.service`를 중지한 뒤 실행한다. 각 명령은 V8 설치 및 롤백과 같은 `/run/lock/carrot-n16-v8-install.lock`을 사용한다. 잠금 경합이 발생하면 실행 중인 작업이 끝난 뒤 다시 시도한다. 락파일은 명령 종료 후에도 경로에 둔다.

활성 `current/tools/jetlink/server.py`는 V8 설치기의 `patched.py` 또는 NX4 CCNC 릴리스와 SHA-256이 일치해야 한다. NX4에서는 같은 디렉터리의 `ccnc_lane_aux.py`도 고정된 SHA-256으로 확인한다. `PYTHONPATH`와 실제로 가져온 `jetlink.__file__`은 같은 릴리스의 `current/n16-wip-abbe9fa5` 패키지를 가리켜야 한다. 아래 예시는 공유 락파일 생성과 캐시 쓰기 권한을 위해 `sudo`로 실행한다. `/path/to`는 실제 경로로 바꾸고 번들 경로의 상위 디렉터리를 미리 준비한다.

```sh
jetlink_runtime=/opt/carrot-jetlink/current/n16-wip-abbe9fa5
jetlink_python=/opt/carrot-jetlink/venv/bin/python
sudo systemctl stop carrot-jetlink.service
sudo env PYTHONPATH="$jetlink_runtime" "$jetlink_python" -B engine.py prepare /path/to/n16_t6w5_noo2.onnx /path/to/t6w5-bundle &&
  sudo env PYTHONPATH="$jetlink_runtime" "$jetlink_python" -B engine.py install /path/to/t6w5-bundle
```

`prepare`는 원본 해시와 텐서 계약을 확인하고 TensorRT 엔진을 생성한다. Orin 빌드는 1 GiB 작업 공간과 최적화 레벨 1을 사용한다. `prepare`와 `install`은 엔진을 역직렬화한 뒤 원본과 같은 입출력 계약 및 3개 프레임의 유한한 출력과 순환 상태를 확인한다. 빌드, 엔진 검사 및 게시 직전에 서비스가 계속 중지돼 있는지 확인한다. 출력 디렉터리에는 `engine.plan`과 `engine.json`이 들어간다. `engine.json`에는 TensorRT 빌더가 기록한 버전, 장치 및 빌드 정보와 함께 모델 ID, 캐시 태그, 엔진 크기와 SHA-256, 전체 `spec`이 들어간다.

`prepare`는 번들 상위 파일시스템에 원본 크기의 3배와 256 MiB의 여유를 요구한다. `install`은 캐시 파일시스템에 플랜 크기와 256 MiB의 여유를 요구한다. `df -h`로 두 경로의 디스크 공간을 확인할 수 있다. 빌드의 실제 디스크 사용량은 TensorRT가 생성하는 플랜 크기에 따라 달라진다.

설치가 완료되면 `/opt/carrot-jetlink/cache/engines/2cfe2d7873b56a2b.<TensorRT 태그>.plan`과 `.json`이 등록된다. 같은 파일시스템에서 완성된 플랜을 먼저 등록하고 JSON을 게시한다. 기존 V8은 별도 SHA 캐시 항목을 사용하며, 설치 후 현재 모델 선택은 콤마의 Jetson 모델 선택 흐름을 따른다.

## 중단 후 재시도 및 서비스 복원

- `prepare`가 번들을 게시하기 전에 실패하면 원인을 해결한 뒤 다시 실행한다. 출력 경로가 이미 존재하면 해당 번들을 확인하거나 새 출력 경로를 지정한다.
- T6w5 플랜만 등록된 상태에서 중단됐다면 같은 번들로 `install`을 다시 실행한다. SHA-256과 크기가 일치하면 기존 플랜에 JSON을 게시한다. JSON만 남았거나 같은 키의 파일이 다르면 설치를 중지한다. 이 경우 주차 상태에서 서비스를 중지한 뒤 실행 중인 설치 작업이 끝났는지 확인하고, 해당 T6w5 키의 `.plan`과 `.json`만 별도 디렉터리로 옮긴 뒤 설치를 재시도한다. V8의 `82c9330e32bee390.*`와 `cache/last-loaded.json`은 보존한다.
- 강제 종료나 전원 차단 후에는 번들 상위의 `.t6w5-prepare-*` 또는 캐시 `engines` 아래의 `tmp-t6w5-install-*`가 남을 수 있다. 서비스를 중지하고 실행 중인 준비·설치 작업이 없음을 확인한 뒤 남은 해당 임시 디렉터리를 정리한다.
- 작업을 위해 서비스를 중지했다면 성공, 실패 또는 중단 후 서비스를 다시 시작한다. 서비스 재시작 때문에 작업이 중단됐다면 재시도 전에 서비스 상태부터 확인한다. 서비스가 올라오지 않으면 아래 명령의 출력에서 실패 원인을 확인한다.

```sh
sudo systemctl start carrot-jetlink.service
systemctl is-active carrot-jetlink.service
sudo journalctl -u carrot-jetlink.service -n 50 --no-pager
```

호스트는 HELLO의 기존 `cached_models`에 전체 모델 SHA를 표시한다. 현재 연결의 `stateful_v2`와 `carrot_nav_u8_v1` 확인 뒤 엔진을 요청한다. 엔진 역직렬화 및 워밍업을 마치면 전체 `spec`을 포함한 `ENGINE_RESP`의 `ready`로 응답한다.
