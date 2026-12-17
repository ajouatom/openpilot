# 콤마에서 원하는 시점에 TUNA-RUST 받기

[위키 홈](README.md) · [GitHub 브랜치](https://github.com/TUNAISGOD/openpilot/tree/TUNA-RUST) · [변경 이력](https://github.com/TUNAISGOD/openpilot/commits/TUNA-RUST)

PC에서 개인 저장소에 변경을 올리고, 콤마에서는 주차 후 당근웹의 **git pull**을 누르는 방식입니다. 기기에 이미 Rust 기반 carrotpilot이 설치된 경우를 기준으로 설명합니다.

| 확인할 항목 | 기대하는 값 |
|---|---|
| GitHub 저장소 | `https://github.com/TUNAISGOD/openpilot.git` |
| 콤마의 브랜치 | `TUNA-RUST` |
| 이 문서에서 추가하는 원격 이름 | `tuna` |
| 콤마가 따라갈 원격 브랜치 | `tuna/TUNA-RUST` |

## Jetson Orin 연결 시 추가 다운로드

USB Orin 사용자는 Git Pull 후 첫 주차 연결에서 [LS2 Nav v2 A0 자동 설치](Jetson.md)가 시작될 수 있습니다. 콤마4 패키지와 별도로 모델 원본 약 757MiB를 내려받습니다. 기존 선택은 유지됩니다. 엔진을 만드는 동안 젯슨 주행 모델을 사용할 수 없으므로 준비와 복귀가 끝날 때까지 주차 상태를 유지하세요.

## 업데이트 후 달라지는 소리

콤마4에서 [Jetson 지연 음성](Jetson.md)과 [ATC 방향지시등 사용 중 사각지대 경고](Driving.md)를 들을 수 있습니다. 별도 음원 다운로드나 Jetson 재설치는 필요 없습니다. 내부 모델의 동시 대기 기능은 기본으로 꺼져 있습니다.

## 평소 업데이트

진행 방향과 첫 회전 확인 기능은 기존 사전 컴파일 버전 `9e5fc9ee`에서 아래 표의 **새 설치 도우미를 사용한 이후 업데이트** 절차로 받습니다. 업데이트 뒤 당근웹을 새로고침하면 지도 표시가 갱신됩니다. 순정 내비의 다음 회전을 기다리는 동안에도 차량 방향을 확인할 수 있습니다.

이미 위 표대로 연결돼 있다면 이 절만 따라 하세요.

콤마4는 PC에서 미리 컴파일한 ARM64 실행 파일을 받습니다. Git에 기록된 빌드 커밋, 파일 목록과 SHA-256을 검사한 뒤 설치합니다. 콤마4에서 Rust를 다시 컴파일하지 않습니다.

| 이미 TUNA-RUST를 사용하는 경우 | 당근웹에서 받기·준비 | 재부팅과 서비스 복귀까지 총 예상 시간 |
|---|---|---|
| 기존 방식에서 첫 전환 | 소스 약 1~3분 | 재부팅 중 패키지 다운로드와 설치를 포함해 약 3~8분 |
| 새 설치 도우미를 사용한 이후 업데이트 | 소스와 패키지 약 1~4분 | 약 2~6분 |

기존 자산을 재사용하고 안정적인 네트워크를 사용할 때의 추정입니다. 이번 실행 파일 묶음은 약 249MiB입니다. 최초 설치, 느린 핫스팟, 공간 부족이나 다운로드 재시도 때는 더 걸립니다. 첫 전환은 재부팅 후에도 인터넷 연결이 필요합니다. PC에서 빌드하는 시간은 포함하지 않았습니다.

콤마4가 주행 상태이면 본체 **설정 → 기기 → update openpilot** 버튼을 사용할 수 없습니다. 누른 채 주행 상태로 바뀌어도 요청을 보내지 않습니다. 신호 대기처럼 잠시 정차해도 주행 상태가 유지될 수 있습니다. 주행을 종료하면 업데이트 진행 상태에 맞게 버튼이 돌아옵니다. 이 제한은 본체 버튼에 적용됩니다. 당근웹과 6999 복구 화면에서는 아래 주차 절차를 지켜 주세요.

1. 주차하고 주행 보조를 해제합니다. 네트워크와 전원이 유지되는 상태에서 작업합니다.
2. 당근웹의 **자동 업데이트**를 끄고 **업데이트 후 자동 재부팅**을 **재부팅 안 함**으로 설정합니다. 이 설정은 기기마다 확인합니다.
3. **도구 → Git Commands**에서 현재 저장소와 브랜치를 확인한 뒤 **git pull**을 누릅니다. 업데이트 결과와 받은 커밋을 확인합니다.
4. 새 버전을 받았으면 주차 중 재부팅합니다. 콤마4는 다음 시작 때 검증된 실행 파일을 설치합니다. 정상 화면이 뜬 뒤 버전을 확인합니다. 이미 최신이면 업데이트를 위해 재부팅할 필요가 없습니다.

당근웹에서 업데이트 유무를 확인해도 얕은 복제본의 소스가 자동으로 바뀌지 않습니다. 수동 Pull을 누르면 현재 브랜치에 연결된 원격 브랜치만 가져옵니다. 새 버전이 기존 커밋에서 이어지는지 확인하기 위해 필요한 만큼 이력을 더 받습니다. 첫 부모 기준 65개 범위에서 확인할 수 없거나 이력이 갈라진 경우 기존 코드를 유지하고 중단합니다. 이때는 브랜치와 추적 대상을 확인하세요.

GitHub에 새 커밋이 생긴 시점, 콤마가 코드를 받은 시점, 새 빌드가 실행되는 시점은 서로 다릅니다. Jetson의 서버는 그대로 유지하며 LS2 엔진은 업데이트 후 주차 연결에서 준비합니다. [Jetson 모델 선택](Jetson.md)은 별도로 확인하세요.

## 최초 한 번만 연결하기

기존 로컬 패치 브랜치와 공개 브랜치의 파일이 같아도 Git 이력이 다를 수 있습니다. 처음에 공개 브랜치를 따로 연결해 둬야 다음부터 **git pull**로 업데이트할 수 있습니다. 다른 저장소에서 운용 중인 `origin` 주소는 그대로 둡니다.

### 1. 기존 설치 상태와 백업 확인

아래는 콤마의 SSH 셸에서 실행하는 명령입니다. 사용 중인 코드와 기기 전용 변경, 다른 로컬 브랜치 등 보존할 내용은 먼저 PC에 별도로 백업하세요. 기기의 [빌드 후 정리 작업](../../rust/tools/device_cleanup.sh)이 다른 브랜치와 이전 이력, 오래된 설치본을 정리할 수 있습니다. 기기 안에 만든 태그만으로는 복구를 보장할 수 없습니다.

```sh
cd /data/openpilot
git status --short --branch
git branch -vv
git remote -v
git rev-parse HEAD
df -h /data
```

- 변경 파일, 미추적 파일 또는 별도의 로컬 커밋이 있으면 먼저 검토하고 백업합니다. 전환을 위해 변경을 강제로 지우지 마세요.
- 당근웹 자동 업데이트와 별도로 **시스템 → 소프트웨어 → 소프트웨어메뉴활성화**(`SoftwareMenu`)가 켜져 있으면 기기 업데이트 프로세스도 동작할 수 있습니다. 수동으로만 관리하려면 해당 설정과 이미 대기 중인 업데이트를 확인합니다.
- 당근웹의 **change branch**는 원격 저장소 주소를 추가하는 기능과 다릅니다. `tuna`나 `TUNA-RUST`가 이미 있다면 아래 새 연결 명령을 반복하지 말고, 주소와 추적 대상을 먼저 확인하세요.

### 2. 개인 저장소의 브랜치 연결

기존 Rust 설치에서 처음 연결할 때만 실행합니다. 아래 명령은 다른 업데이트가 진행 중이거나 변경 파일 또는 대기 중인 설치본이 있으면 전환을 중단합니다. 첫 연결에서는 필요한 파일을 GitHub에서 더 받을 수 있습니다.

```sh
(
  set -eu
  cd /data/openpilot
  exec 9>"${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}"
  flock -n 9
  test ! -e /data/safe_staging/finalized
  test ! -e /data/safe_staging/.runtime-update-journal.json
  changes=$(git status --porcelain)
  test -z "$changes"
  test -z "$(git branch --list TUNA-RUST)"
  git remote add -t TUNA-RUST tuna https://github.com/TUNAISGOD/openpilot.git
  git fetch --no-tags --depth=1 --filter=blob:none tuna refs/heads/TUNA-RUST:refs/remotes/tuna/TUNA-RUST
  git switch --track -c TUNA-RUST tuna/TUNA-RUST
  git rev-parse --abbrev-ref --symbolic-full-name '@{upstream}'
  git status --short --branch
)
```

마지막 두 명령에서 `tuna/TUNA-RUST`와 `## TUNA-RUST...tuna/TUNA-RUST`를 확인합니다. 중간에 실패하면 먼저 `git status -sb`와 `git remote get-url tuna`로 실제 상태를 확인합니다. 주소가 일치하고 새 로컬 브랜치가 아직 없으면 중단 원인을 해결한 후 원격 추가 단계를 건너뛰고 다시 받을 수 있습니다.

전환에 성공하면 주차 중 재부팅해 설치를 마칩니다. 이후에는 위의 **평소 업데이트** 절차를 사용하세요.

## 받은 버전과 실행 버전 대조

```sh
cd /data/openpilot
git status -sb
git rev-parse HEAD
cat rust/.device-built
```

`HEAD`는 받은 배포 커밋이며 `rust/.device-built`는 설치된 버전입니다. 두 값이 일치하고 정상 화면이 뜨는지 확인합니다. 실행 파일을 만든 소스 커밋은 배포 커밋의 바로 앞에 있으며 `rust/tuna-c4-manifest.json`의 `source_commit`에서 확인할 수 있습니다.

**패키지 검증이 실패하면** 새 도우미는 소스 전환 전에 중단합니다. 부팅 중 설치가 중단되면 다음 시작 때 미완료 변경을 복구하고 설치를 재시도합니다. 설치가 실패하면 기존 실행 버전으로 소스를 되돌릴 수 있는지 검사합니다. 이전 설치가 없거나 수정한 파일과 충돌하면 자동 복구가 어려울 수 있습니다. 이때는 주차 상태에서 6999 복구 화면과 네트워크, 여유 공간을 확인하세요. 첫 업데이트 때 Wi-Fi 연결이 늦어지면 다운로드를 재시도합니다. 이전 버전으로 돌아왔다면 인터넷 연결을 확인하고 당근웹에서 다시 Git Pull을 누르세요. 재부팅 전까지 이번 설치 결과를 `/tmp/tuna-c4-install.log`에서 확인할 수 있습니다. [패키지 제작과 검증 방법](../../rust/tools/tuna-c4.md)

**업데이트가 거절될 때** 이 버전의 당근웹은 [추적 브랜치 확인](../../rust/crates/carrot-server/src/git_config/repair.rs) 후 [단순 전진 병합](../../rust/tools/device_stage_update.sh)을 시도합니다. 로컬과 원격 이력이 갈라졌다면 자동으로 합치지 않습니다. 이때 `git reset`, `git sync`, `reset repo`로 해결하려 하면 보존하려던 변경을 잃을 수 있습니다. 현재 브랜치와 백업을 먼저 확인하세요.
