# Carrot Web

기기 웹은 포트 7000에서 실행한다. 포트 6999의 복구 화면은 같은 프로그램을 `scripts/carrot_recovery.sh`가 부팅 초기에 따로 실행한다.

- 서버와 기기 화면은 [webapp](webapp/)에서 관리한다.
- [Actions](../../../.github/workflows/carrot-web.yaml)가 두 아키텍처에서 빌드한다. 기기에는 서명된 ARM64 패키지를 Git으로 전달한다.
- [시작 스크립트](../../../scripts/carrot_web_watchdog.sh)는 기기 주소를 선택하고 설치본을 검증한다. [manager 진입점](carrot_server.py)도 같은 스크립트를 사용한다.
- [이전 웹 주소](web/)에는 최초 전환용 안내와 공용 주행 목록만 남긴다. [기존 모듈 경로](server/services/)는 기기 복구와 업로드 주소 조회에만 사용한다.

기존 웹에서 업데이트 후 재부팅한다. 첫 기동에 실패하면 SSH에서 `/tmp/carrot_server.log`를 확인한다. 이전에 승인한 버전이 있으면 시작 시 복귀를 시도한다.
