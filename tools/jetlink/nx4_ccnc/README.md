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
