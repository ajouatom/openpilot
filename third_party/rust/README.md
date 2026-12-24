# 기기용 Rust

기기에서 인터넷 없이 Rust 코드를 빌드하기 위한 공용 환경입니다. 여기 있는 것만으로는 아무 일도 하지 않습니다. 누군가 `build.sh`를 불러야 풀고 빌드합니다.

| 파일 | 하는 일 |
|---|---|
| `*.tar.xz` | Rust 공식 배포 파일(`rustc`, `cargo`, 표준 라이브러리, aarch64). 라이선스 전문은 파일 안에 있음 |
| `VERSION`, `SHA256SUMS` | 버전과 해시. 다르면 풀지 않음 |
| `toolchain.py` | 해시 확인 후 한 번만 풀기 |
| `build.sh` | Cargo 작업 폴더 하나를 빌드 |

```bash
third_party/rust/build.sh <작업 폴더> <결과 파일>...
```

작업 폴더에는 같은 버전을 적은 `rust-toolchain.toml`과 `Cargo.lock`이 있어야 하고, 외부 라이브러리를 쓰면 소스도 함께 있어야 합니다(`cargo vendor`).

## 기기에 생기는 폴더
```text
/data/carrot_rust/
  toolchain/<버전>/   푼 Rust
  build/<이름>/       중간 파일. 전원이 꺼지면 다음에 이어서 사용
  out/<이름>/         성공한 결과
  <이름>.log          마지막 빌드 기록
```

- 빌드가 실패하거나 중단되면 `out`의 이전 결과는 그대로 남습니다.
- 종료 코드: 0 성공, 1 빌드 실패, 2 이 기기에서 빌드할 수 없음, 124 시간 초과(`CARROT_RUST_TIME_LIMIT`, 초).
- 주행 중에는 부르지 않습니다. 부르는 쪽에서 확인합니다.
- Carrot Web은 완성 파일만 쓰므로 지금은 이 폴더를 사용하지 않습니다. 필요해지면 같은 방법으로 부를 수 있습니다.

## 버전 올리기
`https://static.rust-lang.org/dist/`에서 파일 3개를 받아 서명을 확인하고 `VERSION`, `SHA256SUMS`, 각 `rust-toolchain.toml`을 함께 바꿉니다. 올릴 때마다 저장소가 약 100 MB 커지므로 꼭 필요할 때만 합니다.

## 시험
```bash
python3 third_party/rust/tests/test_rust_env.py
```
aarch64에서는 실제 Rust로 빌드까지 합니다.

부팅 빌드에서 확인된 처리(메모리 부족, 전원 차단 뒤 빈 파일)는 `bin9208/carrot-rust-dev`의 `rust/tools/device_build.sh`를 참고했습니다.
