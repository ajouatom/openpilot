# 콤마4 사전 컴파일 패키지

PC 또는 WSL의 AGNOS ARM64 릴리스 빌드 결과를 묶습니다. 빌드에 사용한 커밋을 지정하고, `--bin-dir`에는 `aarch64-unknown-linux-gnu/release` 디렉터리를 지정합니다.

```bash
python3 rust/tools/tuna_c4_package.py pack --root . \
  --source-commit "$(git rev-parse HEAD)" \
  --bin-dir /path/to/aarch64-unknown-linux-gnu/release \
  --output-dir /path/to/release
```

`tuna-c4.tar.gz`를 `tuna-c4-<빌드 커밋 SHA>` GitHub 릴리스에 올립니다. 생성된 `tuna-c4-manifest.json`을 `rust/tuna-c4-manifest.json`으로 복사하고, 이 파일만 변경하는 커밋을 빌드 커밋 바로 뒤에 둡니다. 게시 전 해당 커밋으로 매니페스트와 패키지를 함께 검증합니다.

```bash
python3 rust/tools/tuna_c4_package.py verify --root . \
  --commit HEAD --archive /path/to/release/tuna-c4.tar.gz
python3 rust/tools/tests/test_tuna_c4_package.py -v
```

이전 당근웹에서 처음 Git Pull을 하면 소스가 먼저 바뀌므로 재부팅 때 패키지를 받습니다. 새 업데이트 도우미가 설치된 뒤에는 수동 Git Pull에서 파일을 검증한 후 소스를 전환합니다. 콤마4는 Git에 포함된 런타임 자산을 준비하고 실행 파일을 설치합니다. 이후 현재 버전의 정상 부팅에는 패키지 다운로드가 필요 없습니다.

설치 중 전원이 끊기면 다음 부팅에서 이전 런타임을 복원한 뒤 설치를 다시 시도합니다. 설치가 실패하면 기존 실행 파일에 대응하는 이전 커밋으로 돌아갈 수 있는지 확인합니다. 전환과 충돌하는 로컬 수정이 있으면 Git의 `--keep` 검사에서 멈추고 복구 화면을 띄웁니다. 첫 설치에 실패해 기존 버전이 없을 때는 6999 복구 화면에서 오류 원인을 확인할 수 있습니다.

다운로드 전 Wi-Fi와 DNS가 준비될 시간을 두고 재시도합니다. 기존 Git 원격 이름이 `origin`이 아닌 경우에도 얕은 복제본의 누락된 빌드 커밋은 TUNA-RUST 공개 저장소에서 확인합니다. Git이 관리하는 펌웨어는 압축 자산에 있는 버전으로 교체하지 않습니다. Git LFS 자산은 파일의 크기와 해시, Git 필터가 만든 포인터가 소스와 일치해야 설치합니다. 기존 로컬 빌드 캐시와 주행 기록은 이 설치 도구에서 삭제하지 않습니다.
