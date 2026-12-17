# Jetson의 NX4 CCNC 보조 모듈

[TUNA-RUST 기능 설명](../../../docs/TUNA-RUST/Jetson.md) · [T6w5 엔진 준비](../n16_kr_t6w5/README.md)

Jetson의 Jetlink 서버가 CCNC 차선·주변 차량 표시 요청을 처리할 때 쓰는 배포 소스입니다. 콤마에서 Git Pull을 해도 Jetson의 서비스나 실행 파일은 변경되지 않습니다.

- [server.patch](server.patch)는 **V8 설치 패키지의 `patched.py`** 를 작업용 복사본의 `tools/jetlink/server.py`에 둔 상태에서 적용합니다. 이 저장소의 일반 `tools/jetlink/server.py`는 패치 대상과 버전이 다릅니다.
- [ccnc_lane_aux.py](ccnc_lane_aux.py)는 차선과 물체 인식을 별도의 CPU 작업으로 처리합니다. NX4 서버는 이 파일을 서버 스크립트와 같은 디렉터리에서 불러옵니다.
- [lane_strip_v4.onnx](../../../openpilot/selfdrive/carrot/xiaoge/assets/lane_strip_v4.onnx)는 차선 종류를 분류합니다. 배포할 때 보조 모듈과 같은 디렉터리에 있어야 합니다. 주행 모델 엔진과는 별개의 소형 모델입니다.

## 오프라인 대조 방법

아래 명령은 위 구조를 갖춘 **별도 작업용 복사본의 루트**에서 실행합니다. `patch_file`에는 이 디렉터리의 패치 파일 절대 경로를 지정합니다. 입력 해시가 다르면 적용을 중단합니다.

```sh
sha256sum tools/jetlink/server.py
git apply --check "$patch_file" && git apply "$patch_file"
sha256sum tools/jetlink/server.py
```

| 파일 | SHA-256 |
|---|---|
| V8 서버 원본 | `6aac030c0cde72dcb49c5ff15e743468f343fc240030b763f08cd21e0cb85bc5` |
| NX4 서버 패치 적용 후 | `66b592164ad898588e3ac69c653eda2af19523748750a129249ed723e1e4cda5` |
| CCNC 보조 모듈 | `acbe9f5c8be75e498c12afae793e59455f0f76dad92e58d962de65b88beb08b0` |
| 차선 모델 | `4a41cd4dcb8b4778264508c6924661cd449017243a5ee456a0d0232e91d840fb` |

T6w5 엔진 도구가 검사하는 위치는 Jetson의 활성 릴리스 `/opt/carrot-jetlink/current/tools/jetlink/`입니다. NX4 서버를 인식하면 같은 위치의 보조 모듈 해시도 대조합니다. 원본 V8 설치 패키지와 T6w5 주행 모델 가중치 및 장치별 TensorRT 엔진은 이 디렉터리에 포함하지 않습니다.

## 엔진 교체 메모리 보완

[memory.patch](memory.patch)는 설치된 `n16-wip-abbe9fa5` 런타임에서 이전 TensorRT 엔진의 참조를 교체 직후 놓고, 빌드·해제 뒤 남은 힙 메모리를 시스템에 돌려줍니다. LS2 빌드 직후 다음 엔진이 `CUDA out of memory`로 실패한 문제에 대한 보완입니다. 프레임 추론 경로는 바꾸지 않습니다. 실제 젯슨에서 줄어드는 메모리 양은 측정하지 않았습니다.

- 콤마4 Git Pull로 적용되지 않습니다. 활성 릴리스의 **별도 사본** 루트에서 위와 같은 방법으로 `git apply --check`와 적용을 진행하고 해시를 대조합니다. 보호 영역을 쓰기 모드로 바꾸거나 운영 중인 파일을 덮어쓰지 않습니다. 장치 적용은 별도 승인 후 주차 상태에서 이전 릴리스로 돌아갈 경로를 남기고 진행합니다.
- [지연 기록 도구](Timing.ko.md)는 패치 전 해시만 받으므로, 두 가지를 모두 쓰려면 지연 기록 결과물을 먼저 만들어 합친 사본에 이 패치를 적용합니다. 이때 적용 후 해시는 아래 표와 다릅니다.

| 파일 (`n16-wip-abbe9fa5/jetlink/server/`) | 적용 전 SHA-256 | 적용 후 SHA-256 |
|---|---|---|
| `session.py` | `975e36a680fe57a1ed6e865c3bba119903508a0ed21032d83b77295580998591` | `516044029ee4493d1d2fa15c54f9f18bb120b4134e7b680f1f00f17ff26ac8f1` |
| `backends/trt/engine.py` | `44cfa18fa841bf83c70dfeab0e53debf07675c9c7d5ff23838d86eb509762c6e` | `d0921c897edfb8b5960004548c56a751ab293a24fe524bfe7a95d5f2eed5235a` |
