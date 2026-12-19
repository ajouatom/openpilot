# Rust 포팅

이 저장소의 기기 런타임은 Rust로 옮긴 당근파일럿입니다. 원본은 `ajouatom/openpilot`의 `carrot-wip`입니다.
모델을 준비하는 Python과 기존 C/C++ 라이브러리·Panda 펌웨어는 그대로 씁니다.

## 지금 상태

- 원본의 기능이 전부 옮겨진 것은 아닙니다. 빠진 기능과 원본과 다르게 동작하는 부분은 저장소의 `docs/md-upstream-port-gaps.md`, `docs/md-current-state-review-20261111.md`, `docs/md-port-handoff.md`에 있습니다.
- 빌드되고 부팅된다는 것이 주행 검증을 뜻하지 않습니다. 각 변경은 그 커밋으로 실제 주행한 결과가 있어야 확인된 것입니다.
- 브랜치는 둘입니다. `dev-md`는 운전자 모니터링까지 포함하고, `dev`는 운전자 모니터링이 동작하지 않는 시험용입니다. 두 브랜치의 변경은 섞지 않습니다.

## 기기에서 받고 빌드하기

`joongyu01/carrot-wip-optimized`은 커밋 전체 SHA와 설치된 AGNOS 버전이 일치하는 ARM64 실행 파일을 먼저 찾습니다. 모델·카메라 라이브러리·DBC·Panda 펌웨어 준비 과정은 유지합니다. 패키지를 구할 수 없거나 검사에 실패하면 기기에서 컴파일합니다. 새 매니저가 초기화를 마치지 못하면 다음 시작 때 이전 실행 파일을 복구하고 현재 커밋을 다시 빌드합니다. `OPENPILOT_PREBUILT=0`으로 기기 빌드를 선택할 수 있습니다.

1. 차를 세운 상태에서 기기의 `/data/openpilot`을 원하는 커밋으로 갱신합니다.
2. openpilot을 다시 시작하면 필요한 파일을 설치하거나 컴파일합니다. 진행 상황은 화면과 `/data/openpilot-build/build.log`에 나옵니다.
3. 로그에 `Build complete`와 `prebuilt for`가 함께 나오면 사전빌드를 사용한 것입니다. 기기에서 컴파일할 때는 바뀐 범위에 따라 몇 분에서 십여 분이 걸립니다. 처음 설치할 때는 더 오래 걸립니다.
4. 컴파일이 끝나기 전에 전원을 끊거나 다시 갱신하지 마세요. 갱신 직후에는 `sync`를 실행해 두는 것이 안전합니다.

메모리가 모자라 컴파일러가 중단되면 동시에 돌리는 작업 수를 6, 4, 3, 2로 줄여 가며 이어서 시도합니다. 로그에 `Compile stopped with 6 jobs`가 보여도 그 뒤에 `Build complete`가 나오면 정상입니다. 끝까지 실패하면 화면에 오류와 로그 끝부분이 표시되고 openpilot은 시작되지 않습니다. 이때는 같은 로그를 보고, 이전에 빌드된 복구 서비스가 있으면 6999번 포트로 접속할 수 있습니다.

예전 안내에 있던 CPU 계측 도구(`cpu-sample`)는 없어졌습니다.

### 공개 전 기기 시험

- `Joongyu ARM64 prebuilt` 작업은 커밋별로 실행 파일을 만들고 19.8과 20.8용 ZIP에 각각 같은 실행 파일과 버전별 설치 정보를 넣습니다. 저장소 변수 `JOONGYU_PREBUILT_PUBLISH=true`일 때만 시험 릴리스를 게시합니다.
- 공개 전에는 해당 ZIP을 이름 그대로 `/data/openpilot-prebuilt/`에 둡니다. 작업 요약에서 해당 ZIP의 SHA-256을 확인하고, 주차 후 기존 프로세스가 멈춘 상태에서 시작 환경에 `OPENPILOT_PREBUILT=local`, `OPENPILOT_PREBUILT_SHA256=<해시>`를 지정합니다. 이 모드는 GitHub에 요청하지 않습니다.
- 기본 OS는 `19.8-carrot-bt1`입니다. C4·C3X에 이미 설치된 `20.8-carrot-bt1`은 유지합니다. Git 업데이트로 시험 이미지를 설치하지 않습니다. 시험 기기용 파일은 `python3 -I rust/tools/prepare_agnos208.py <원본ZIP> --firmware-dir <펌웨어5종폴더> --output <새폴더>`로 준비합니다.
- C4에서 20.8로 전환하기 전에 **19.8에서 한 번** `bash rust/tools/preserve_agnos19.sh`를 실행합니다. 20.8에 없는 컴파일러와 압축 도구, 영상 코덱을 `/data/openpilot-build/agnos19`에 보존합니다. 기기 빌드를 유지하려면 이 폴더를 남겨 두세요.
- `rust/bin/openpilot-agnos --check-c4-kit <새폴더>`는 7개 파일과 매니페스트만 읽습니다. 기존 `--verify`는 성공하면 부팅 슬롯을 바꿀 수 있습니다. 슬롯 변경과 실제 설치는 별도 작업입니다.

## 폰·Jetson 외부 모델

외부 기기에서 주행 모델을 돌리는 Jetlink의 동작은 [Jetlink 안내](jetlink.md)에 있습니다. 켜고 끄는 설정이나 Shadow 모드는 없으며, 준비되면 정차 중이거나 핸들을 잡은 상태에서 스스로 넘어갑니다.

호환 호스트에는 저장된 Wi-Fi 프로필을 비공개 Jetlink 연결로 전달하며 호스트 준비가
끝난 뒤 추론을 시작합니다. Wi-Fi 암호는 상태 파일과 로그에 남기지 않습니다.
레거시 호스트가 지정된 모델을 요청하면 다운로드를 검증한 뒤 전송하며,
온로드로 전환되거나 케이블이 분리되면 준비를 중단합니다.
