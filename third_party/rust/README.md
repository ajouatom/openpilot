# 기기용 Rust

기기에서 Rust 코드를 빌드하는 도구입니다. 여기 있는 것만으로는 아무 일도 하지 않고, 누군가 `build.sh`를 불러야 Rust를 받아 빌드합니다. 저장소에 넣으면 빌드가 필요 없는 기기까지 모두 100 MB를 받게 되어 넣지 않습니다. 지금은 새 주행 화면의 [`onroad_build.py`](../../openpilot/selfdrive/ui/onroad_build.py)만 부릅니다.

| 파일 | 하는 일 |
|---|---|
| `VERSION`, `SHA256SUMS` | 쓸 버전과 공식 배포 파일의 해시. 다르면 풀지 않음 |
| `toolchain.py` | `static.rust-lang.org`에서 약 100 MB를 한 번 받아 풀기. 끊기면 이어서 받음 |
| `build.sh` | Cargo 작업 폴더 하나를 빌드 |

```bash
third_party/rust/build.sh <작업 폴더> <결과 파일>...
```

작업 폴더에는 같은 버전을 적은 `rust-toolchain.toml`과 `Cargo.lock`이 있어야 하고, 외부 라이브러리를 쓰면 소스도 함께 있어야 합니다(`cargo vendor`).

## 기기에 생기는 폴더
```text
/data/carrot_rust/
  archives/           받은 압축 파일. 다음에는 인터넷 없이 풂
  toolchain/<버전>/   푼 Rust
  build/<이름>/       중간 파일. 전원이 꺼지면 다음에 이어서 사용
  out/<이름>/         성공한 결과
  <이름>.log          마지막 빌드 기록
```

- 빌드가 실패하거나 중단되면 `out`의 이전 결과는 그대로 남습니다.
- 종료 코드: 0 성공, 1 빌드 실패, 2 이 기기에서 빌드할 수 없음, 3 Rust를 아직 다 못 받음(`CARROT_RUST_FETCH_LIMIT`, 초), 124 시간 초과(`CARROT_RUST_TIME_LIMIT`, 초).
- 주행 중에는 부르지 않습니다. 부르는 쪽에서 확인합니다.

## 버전 올리기
`https://static.rust-lang.org/dist/`에서 파일 3개의 서명과 해시를 확인하고 `VERSION`, `SHA256SUMS`, `rust-toolchain.toml`을 함께 바꿉니다.

## 시험
```bash
python3 third_party/rust/tests/test_rust_env.py
```
실제 Rust로 하는 빌드는 GitHub의 `Onroad UI` 작업이 ARM64에서 확인합니다.
