# 설정 이해하기


속도·거리의 mph/ft/mi 표시와 입력은 기기의 미터법 설정을 따릅니다. [단위와 크루즈 길게 누르기](speed-deceleration.md)를 참고하세요.

[English](../en/settings.md)

CarrotAssist 0.2.8의 **폰 직접 음성**에서는 “가속도 설정을 찾아줘”로 관련 항목을 볼 수 있습니다. 기기에서 설정값 조회·변경을 한 번 허용하면 “가속도 설정 0을 240으로 바꿔줘”처럼 이름과 정수를 지정해 변경할 수 있습니다. ChatGPT 계정이나 MCP 등록은 필요 없습니다. 같은 음성 세션에서 “첫 번째 거 240으로 바꿔줘”라고 해도 됩니다. [폰 직접 음성 사용법](carrot-assist.md)

Android [CarrotAssist](carrot-assist.md)에서는 ChatGPT로 설정을 찾고 설명을 듣거나 화면을 열 수 있습니다. 기기와 ChatGPT 양쪽에서 별도 허용하면 현재 값을 조회하고, 대상과 값·증감량이 명확한 명령은 범위 검사 후 재질문 없이 변경합니다(중계 서버0.7.3). 예를 들어 “가속도설정 0을 240으로 변경해”는 저장값을 확인한 뒤 결과만 안내합니다. 모호한 요청이나 AI 추천값은 확인하며, 범위 밖이면 변경하지 않습니다. 지원하는 주행 관련 설정도 같은 방식으로 변경할 수 있습니다. 최초 권한 허용만 정차·주행 보조 해제 상태에서 진행하며, 각 설정의 실제 반영 시점은 기존과 같습니다.

ChatGPT 자체의 실행 승인은 위 기기 허용과 별개입니다. 반복 승인을 원하지 않는 사용자는 본인 ChatGPT의 **설정 → 플러그인 → CarrotAssist → 권한 → 모두 허용**을 선택합니다. 이 플러그인에 허용된 작업 전체에 적용되며, 당근앱이 자동 선택하지 않습니다. 예전 확인 지침이 남으면 **도구 새로 고침 → 새 대화**로 시험하며 코드를 다시 만들지 않습니다. 웹을 터치하면서 대화하려면 전체 ChatGPT 앱에서 백그라운드 음성을 시작하고 CarrotAssist로 돌아오는 [사용 순서](carrot-assist.md)를 따르세요.

같은 음성대화에서 차선변경·크루즈 설정속도를 요청하는 시험 기능은 **음성 차선변경·설정속도 명령 허용** 권한을 양쪽에서 별도로 추가해야 합니다. 설정 변경 권한은 자동으로 확대되지 않습니다. 설정은 내부 현재값·범위 검사와 저장값 검증을 유지하며, 운전 명령은 별도 실행 조건을 따릅니다. [연속 음성대화 사용법과 지원 조건](carrot-assist.md)을 확인하세요.

CarrotAssist 0.2.4에서는 주황색 마이크를 끌어 원하는 곳에 놓으면 위치가 저장됩니다. 짧게 누르면 화면에 열린 당근웹의 계정 연결과 온라인 상태를 확인한 뒤 미니 음성창을 엽니다. 실패하면 ‘다시 확인’을 누르거나 ‘음성비서만 열기’를 선택할 수 있습니다. 휴대폰 측면 버튼으로 직접 호출할 때는 이 앱의 시작 검사를 거치지 않습니다. 0.2.5부터 시작 인사는 새 Git 업데이트가 있을 때 한 번 알려줍니다. 최신 당근웹에서 도구 권한을 허용하면 “네이버지도 띄워줘”로 휴대폰 앱을 열 수 있습니다. 0.2.6부터 기기 내 음성 인식을 지원하는 폰은 “깜박이 설정 열어줘”와 좌우 차로변경을 ChatGPT 등록 없이 직접 요청할 수 있습니다.

도구 버튼의 음성 실행은 별도 **도구 화면·작업 실행 허용**이 필요합니다. 설정 백업·복원 화면 안내와 GitPull·재시작 등의 확인 절차, 처음 연결과 기존 사용자의 재연결 순서는 [CarrotAssist 설명서](carrot-assist.md)에 정리되어 있습니다. 승인 코드는 음성 대화창이 아닌 기기 연결 승인 웹페이지에 입력합니다.

> [!NOTE]
> 이 문서는 `carrot-wip` 코드와 함께 관리하는 사용자 설명서 원본입니다. 사용자 동작이 바뀌면 관련 코드·테스트와 같은 변경에서 이 문서도 갱신합니다.

carrotpilot의 세부 설정은 **Carrot Web에서 모두 확인하고 변경하는 것**을 기준으로 합니다. 장치 자체의 기본 설정 화면은 Wi-Fi, 장치 정보, openpilot 기본 토글과 소프트웨어 업데이트에 사용하고, 아래에서 설명하는 `carrot_settings.json`의 파라미터는 Carrot Web의 **설정** 화면에서 관리합니다.

주행 중 가속도센서로 1.5g 이상의 수평 충격이 의심되면 경고와 10초 취소 안내를 표시합니다. 터치가 없으면 `OpenpilotEnabledToggle`을 꺼짐으로 저장하고 Dashcam 모드로 재부팅하며, 다시 켤 때까지 제어를 사용할 수 없습니다. [감지 조건·취소·복구와 녹화 공백](dashcam-log-sharing.md#충격-의심-시-자동-dashcam-모드)을 확인하세요.

> [!IMPORTANT]
> **현재 지원 상태**
>
> - 설정 변경에 사용하는 인터페이스: **Carrot Web**
> - 당근맨(CarrotMan): 현재 사용자용 앱·외부 연동으로 지원하지 않음
> - CarrotLink: 현재 지원하지 않음
> - 예전 문서의 CarrotMan·CarrotLink 접속·설정 안내는 현재 사용 방법이 아님
>
> 코드나 메시지 내부에 `carrotMan`이라는 이름이 남아 있을 수 있지만, 사용자용 CarrotMan 앱을 지원한다는 뜻은 아닙니다.

## Carrot Web 접속

1. comma 장치와 휴대폰 또는 PC를 같은 네트워크에 연결합니다.
2. 브라우저에서 `http://장치-IP:7000`을 엽니다.
3. 상단 메뉴에서 **설정**을 선택합니다.

예를 들어 장치 IP가 `192.168.0.25`라면 다음 주소를 사용합니다.

    http://192.168.0.25:7000

접속 문제와 다른 화면의 설명은 [Carrot Web](https://github.com/ajouatom/openpilot/wiki/Guide-Carrot-Web)을 참고하세요.

### 웹 화면 구성 기본값

`도구 > Web Settings > 화면 구성`의 처음 설치 기본값은 가로·세로 모두 **영역 1 전체**이며, 영역 1은 **당근비전**, 영역 2는 **당근네비**입니다. `기본값` 버튼은 두 방향을 모두 **영역 1 전체 + 영역 1 당근비전 + 영역 2 당근네비**로 되돌립니다. 화면별 설명은 [Carrot Web 화면 구성](carrot-web.md#화면-구성)을 참고하세요.

실시간 주행 화면에서 경로를 보려면 영역 2를 **Mapbox 지도**로 바꾸고 **분할 화면** 또는 **영역 2 전체**를 선택하세요.

## 설정 화면 사용법

Carrot Web 설정 화면에서는 다음 기능을 사용할 수 있습니다.

- **분류 탐색**: 대분류, 중분류, 세부 구역 순서로 설정을 찾습니다.
- **검색**: 화면 제목이나 파라미터 이름으로 원하는 항목을 찾습니다.
- **즐겨찾기**: 설정 항목을 길게 눌러 추가하거나 제거합니다.
- **프로필**: 현재 설정 묶음을 이름을 붙여 저장하고 다시 적용합니다.
- **설정 비교**: 프로필이나 백업의 값과 현재 값을 비교한 뒤 적용합니다.
- **초기화**: 전체 설정을 처음 설치할 때의 기본값으로 되돌립니다.
- **파일·QR(빠른 응답) 코드 백업**은 도구 화면에서 만들고 복원합니다. 이전 백업을 적용해도 주행 번호는 이어집니다. [기기에 유지되는 다섯 값](carrot-web.md#settings-백업과-복원)은 복원 대상에서 제외됩니다.

전체 초기화나 다른 차량의 백업 적용은 많은 값을 한꺼번에 바꿉니다. 먼저 현재 설정을 별도 프로필과 파일로 보관하세요.

### 항목별 상세 설명

설정 항목의 값 조절 부분을 제외한 본문을 누르면 해당 항목의 상세 화면으로 이동합니다. 기존 설정 박스 아래의 정보 박스에는 **설명**, **인기값**, **이력** 탭이 항상 표시되며 **설명**이 기본으로 열립니다. 데이터가 없는 탭도 사라지지 않고 빈 상태를 표시합니다.

- **설명**은 GitHub에서 검증·게시된 현재 언어의 설정 설명을 우선 표시합니다.
- 게시 인덱스와 설명 페이지의 해시가 모두 맞는 내용만 표시합니다.
- 요청이 실패하거나 내용이 올바르지 않으면 마지막으로 검증된 브라우저 저장본을 사용합니다.
- 검증된 원격 정상본이나 저장본이 없으면 장치 내부 문서로 대체하지 않고 빈 상태를 표시합니다.
- **인기값**은 수집된 차량의 값 분포를 참고용으로 표시하며 권장값을 뜻하지 않습니다.
- **이력**은 최근 변경 3건을 먼저 표시하고, 기록이 더 있으면 전체 이력을 열 수 있습니다.
- 네트워크나 문서 처리에 문제가 생겨도 설정값 확인·변경 기능은 계속 사용할 수 있습니다.
- Carrot Web이 한국어이면 한국어 원문, 영어이면 영어 원문을 표시합니다.
- 중국어 상세 원문이 아직 없으면 중국어 제목·짧은 설명은 유지하고 상세 설명만 영어로 표시합니다.
- GitHub Wiki의 우측 `사용 설명서 > 설정 이해하기 > 전체 설정`에서는 Carrot Web과
  같은 한국어 메뉴 계층·순서로 개별 설정 페이지를 찾을 수 있습니다. 중앙 전체 설정
  문서에서는 한국어·영어·중국어 목록을 함께 제공합니다.

가로·세로 화면 모두 기존 설정 박스 다음에 정보 박스가 세로로 이어집니다. 배율과 기본값 버튼의 위치와 동작은 기존 설정 박스 안에서 유지됩니다.

검증된 게시 설명은 현재 설정 코드의 기본값·범위·선택지를 기준으로 작성됩니다. 화면의 짧은 설명과 상세 설명이 다르면 현재 브랜치의 설정 코드와 함께 문제를 확인하세요.

## 숫자와 기본값 읽는 법

`carrot_settings.json`의 각 항목에는 다음 정보가 들어 있습니다.

| 필드 | 의미 |
|---|---|
| `name` | 코드와 Params에서 사용하는 고유 이름 |
| `title` | Carrot Web에 표시되는 한국어 제목 |
| `descr` | 값의 방향, 모드 번호와 주의사항 |
| `min` / `max` | 입력 가능한 범위 |
| `unit` | 한 번에 바꾸기를 권하는 크기. 새 Carrot Web의 `+`와 `-`는 버튼에 표시된 `x1`~`x100`만큼 움직임 |
| `default` | 처음 설치할 때의 값. `기본값` 버튼과 초기화가 되돌리는 값 |

### 현재 값이 가장 우선입니다

2026 스타리아 EV는 차량 선택에서 `Hyundai Staria EV 2026`을 사용합니다. 기존 스타리아 선택은 자동 변경되지 않으며, HDA2·카메라 SCC 설정은 차량 배선에 맞춰 별도로 확인합니다. [차량 선택 안내](carrot-web.md#도구-화면)를 참고하세요.

업데이트 후에도 장치에 저장된 영구 설정은 유지될 수 있습니다. JSON의 `default`, 제목 괄호 안 숫자, 다른 사용자의 설정값보다 **내 장치의 Carrot Web에 표시된 현재 값**을 먼저 기록하세요.

`default`는 모든 차량에 권장되는 튜닝값이라는 뜻이 아닙니다. 차종 기본 튜닝과 이미 저장된 값에 따라 실제 시작값이 다를 수 있습니다.

### 배율과 단위를 확인합니다

| 표시 예 | 저장값 | 실제 의미 |
|---|---:|---:|
| `TFollowGap1 x0.01s` | `110` | 1.10초 |
| `SteerActuatorDelay` | `30` | 0.30초 |
| `LateralTorqueAccelFactor x0.001` | `2500` | 2.500 |
| `StopDistanceCarrot` | `550` | 5.50m(550cm) 기준 값 |
| 비율 `%` | `105` | 105% |

항목 이름과 설명에 적힌 `x0.01`, `x0.001`, `cm`, `km/h`, `%`를 생략하면 값의 크기를 잘못 이해할 수 있습니다.

## 전체 설정 지도

현재 `carrot_settings.json`에는 **289개 파라미터**가 있습니다. 첫 화면에는 큰 설정만 나오고, 자주 바꾸지 않는 설정 157개는 관련된 설정 아래에 접혀 있습니다. 줄에 **세부 설정 (개수)**가 보이면 그 글자나 줄을 눌러 여세요. 새 당근웹은 접힌 설정을 줄 아래에 이름으로 보여 줍니다.

지금 차와 기기에서 아무 일도 하지 않는 설정은 목록에 나오지 않습니다. 차는 마지막 주행에서 알아낸 정보(브랜드, CAN-FD 여부, 조향각·토크 조향, openpilot 가감속 여부 등)로, 기기는 C4·C3로 가립니다. 예를 들어 아이오닉 5 PE + C4에서는 약 90줄이 나오고 토크 조향·Tesla 설정은 나오지 않습니다. 아직 주행한 적이 없거나 대시캠으로만 쓰는 차에서는 차에 따라 숨기지 않습니다.

숨은 설정도 **검색**하면 `지금 차와 기기에서는 효과 없음` 표시와 함께 나옵니다. 저장한 값, 백업·복원, 프로필, 즐겨찾기와 이력은 그대로입니다. 쓰지 않는 차에서도 다른 기능을 막는 값(예: `CanfdBlinkerKick`)이 기본값이 아니면 숨기지 않습니다. Jetson·B1처럼 나중에 꽂는 장치의 설정은 장치가 없어도 나옵니다.

아래 개수는 접힌 것과 숨은 것을 모두 넣은 수입니다.

| 대분류 | 항목 수 | 중분류 |
|---|---:|---|
| 주행 제어 | 190 | 시작·오토, Tesla, 버튼·프리셋, 차량 조향, 속도·감속, 크루즈·차간 |
| 차량·하드웨어 | 26 | 현대·기아, 깜박이 제어, CANFD·HDA, 레이더, 운전자 모니터링, 차량 보조, 기기 하드웨어 |
| 화면 표시 | 34 | 정보 표시, 경로 표시, 밝기·주행화면, 외부 HUD |
| 시스템 | 8 | 녹화·전원, 카메라, 네트워크·지도, 사운드, 소프트웨어 |

이 브랜치 전용 [Joongyu Lab](#joongyu-lab) 메뉴(31개)는 설정 대분류 맨 앞에 있으며 방향지시등 설정, 크루즈·속도, [CAN-FD] 사각지대 카메라, 기기로 나뉩니다.

## Joongyu Lab

`Joongyu Lab`은 이 브랜치 전용 메뉴로, 아래 설정 31개를 모았습니다. `VirtualShiftTest`와 `VirtualShiftFeel`만 새 설정이고 나머지는 기존 메뉴에서 옮겨 온 것이라 설명은 원래 자리에 있습니다. 방향지시등 설정은 [깜박이 제어](#깜박이-제어)·[깜박이 자동제어](#깜박이-자동제어-시험-브랜치)·[차로 변경](lane-change.md), 정차·출발 보정 3개는 [정차·출발 보정](#stop-go-assist), 가상 변속은 [가상 변속](#virtual-shift), 사각지대 카메라는 [차량·하드웨어](#차량하드웨어)를 보고, [CCNC] 차선변경 보류, `AutoRoadSpeedOnEngage`, `PaddleSignalPriority`, `GpsSpeedCalib`과 기기 설정은 Carrot Web 설정 화면의 설명을 참고하세요.

| 메뉴 | 설정 |
|---|---|
| 방향지시등 설정 > [CAN-FD·CAN] Kick — 핸들로 차선을 넘으면 깜빡이 | `CanfdBlinkerKick`과 세부 설정 `CanfdBlinkerKickMode`, `CanfdBlinkerKickModelMode`, `CanfdBlinkerSpas2Only`, `CanfdBlinkerKickNoLever`, `CanfdBlinkerKickNoStock`, `CanfdBlinkerKickTest` |
| 방향지시등 설정 > [CAN-FD] 외부장치 Jetson·B1 | `AutoBlinkerControl`, `ManualLaneChangeIndicator`, `ManualTurnIndicator`, `ModelDesireIndicator`, `ModelPathIndicator` |
| 방향지시등 설정 > [CAN-FD] 레버 판단 (0x3C1 읽기) | `BlinkerLatchedTurn`, `LeverTurnIntent`, `LaneChangeLeverWait` |
| 방향지시등 설정 > [CCNC] 차선변경 보류 | `TunnelLaneChangeHold`, `RoundaboutLaneChangeHold` |
| 크루즈·속도 | `AutoRoadSpeedOnEngage`, `PaddleSignalPriority`, `StopGoLongAssist`, `StopGoStopStrength`, `StopGoStartStrength`, `GpsSpeedCalib` |
| [CAN-FD] 사각지대 카메라 | `CanfdBvmReverse`, `CanfdBvmView`, `CanfdBvmAltTime` |
| 기기 | `ScreenOn`, `RadarCutInLoadShed`, `ObdBleDongle`, `VirtualShiftTest`, `VirtualShiftFeel` |

`AutoRoadSpeedOnEngage`(기본 꺼짐)를 켜면 `RES(+)`는 도로 제한속도로, `SET(−)`는 현재 속도로 크루즈를 켭니다. IC 램프·분기점에서 이미 제한보다 빠르면 `RES(+)`도 현재 속도로 켭니다. 제한속도를 모르면 `RES(+)`는 도로 종류에 따라 고속도로 100, 분기점·일반도로 50, IC 램프 40, 휴게소 30km/h로 켭니다(순정 내비가 도로 종류를 알려 주는 차만).

## 주행 제어

주행 제어는 주행 동작에 영향을 줄 수 있는 190개 항목입니다. 한 번에 여러 값을 변경하지 마세요.

<a id="start-auto"></a>
### 시작·오토 — 9개; Tesla — 18개

| 세부 구역 | 파라미터 | 용도 |
|---|---|---|
| 시작 동작 | `AlwaysLateral`, `AutoEngage`, `DisableMinSteerSpeed` | 상시 조향, 주행 시작 시 자동 활성화, 저속 조향 제한 |
| 주행 제어 > Tesla 전용 > Tesla 기능 | `TeslaAutoTurnSignals`, `TeslaCanTrafficStop`, `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`, `TeslaAutoSpeedLimit`, `TeslaSpeedSync`, `TeslaDashSpeed`, `TeslaWheelHoldAction`, `TeslaStalkHoldAction`, `TeslaWheelLeftTap`, `TeslaWheelRightTap`, `TeslaWheelLeftHold`, `TeslaWheelRightHold`, `TeslaStalkHalfTap`, `TeslaStalkFullTap`, `TeslaBlindspotAlert`, `TeslaBlindspotMuteStopped` | [Tesla 설정](tesla.md), 기본 꺼짐, 전체 재시작 필요 |
| 오토크루즈 | `AutoCruiseControl`, `AutoGasTokSpeed`, `AutoGasCancelSpeed`, `AutoGasSyncSpeed`, `CruiseOnDist` | 크루즈 자동 활성화와 가속 페달 입력 시 동작 |

- `AlwaysLateral`: 크루즈가 켜져 있지 않아도 조향 제어를 허용합니다. Tesla 화면의 세 손가락 접촉으로 실험 모드 대신 이 설정을 즉시 전환합니다. 끄더라도 활성 주행 제어의 조향까지 해제하지는 않습니다. 지원 Tesla 차량에서는 전진 기어의 실제 정차 상태에서도 조향할 수 있으며, 최소 조향 속도 이하로 이동할 때의 제한은 유지됩니다. [Tesla 제어 진입](tesla.md#engagement-and-standstill)을 참고하세요.
- 지속적인 CAN 제어기 오류 또는 반복되는 캐스퍼 전방 안전 시스템 오류가 확인되면 경고와 함께 상시 조향도 해제되며, 오류가 해소되기 전에는 다시 켤 수 없습니다.
- 상시 조향도 시스템 시작 후 최초 준비 확인 전에는 조향하지 않습니다. 모델·차량 파라미터·자세 정보 등 필수 입력이 한 번 정상으로 확인되면 이 시작 검사는 종료되며, 이후 입력의 일시적 불량이나 조향 해제·재작동으로 다시 차단하지 않습니다. 기존 주행 중 안전 처리는 그대로 유지됩니다. 초기 대기시간 경과만으로 준비를 통과하지 않습니다.
- `AutoEngage`: `0` 끄기, `1` 조향 ON, `2` 조향 ON과 크루즈 대기입니다.
- `TeslaAutoTurnSignals`: 기본 꺼짐이며 재부팅 후 적용됩니다. 차량 CAN과 실제 스토크가 있는 Model 3/Y에서 회전 desire 시작 시 점등하며 준비나 거리만으로 켜지지 않습니다. 실측 방위·핸들 복귀로 완료하고 확인된 회전만 신선한 횡방향 허용 아래 정차 대기합니다. 차로변경 준비 점등은 유지하며 조향·출발 권한은 늘리지 않습니다. 조건과 폐쇄 시험장 검증은 [Tesla 자동 방향지시등](tesla.md#자동-방향지시등)을 참고하세요.
- `TeslaCanTrafficStop`: 독립적인 기본 꺼짐 Tesla CAN 빨간불 정지이며 재시작이 필요합니다. 순정 TACC가 아닌 실제 openpilot 종제어와 지원 8바이트 비전 APP 프로필이 필요합니다. 126m 미만에서 확인된 빨간불 제약을 추가하고 초록불은 이 제약만 해제합니다. 신호 고장은 인계·soft-disable을 요청하고 다른 차종은 무시합니다. 프로토콜·페달 개입·폐쇄 시험장 한계는 [Tesla CAN 정지](tesla.md#can-빨간불-정지)를 참고하세요.
- `TeslaManualLaneSignals`, `TeslaModelDesireSignals`, `TeslaModelPathSignals`: 독립적인 기본 꺼짐 Tesla 램프 관찰 옵션이며 재부팅이 필요합니다. 모두 `TeslaAutoTurnSignals`·`ShareData`와 30km/h 이상에서 신선한 ONNX 연속 점선·인접 차로 형상이 필요합니다. 수동 토크·접근은 크루즈 없이 가능하고 모델 의도·경로 예측은 횡제어 활성이 필요하며 오점등할 수 있습니다. 점선은 색상·진행 방향 증거가 아닙니다. 조향 권한·내비 회전 사전점등·유턴 기능은 추가하지 않습니다. 완료·시각·실차 검증 한계는 [Tesla 안내](tesla.md#선택형-차로변경-램프-관찰)를 참고하세요.
- `AutoCruiseControl`: 현대·기아 차량용 오토크루즈와 소프트홀드 관련 설정입니다.
- `TeslaAutoSpeedLimit`: 기본 꺼짐, 전체 재시작 필요. 켜면 추가 차량 CAN·alpha 종제어 조건에서 차량 DAS 제한속도에 맞춰 자동 휠 조절을 허용합니다. 끄면 자동 송신만 중지하며 수동 휠은 유지합니다. 기존 자동 활성화도 이제 직접 켜야 합니다. 내비·Carrot 속도 제어 중에도 설정속도를 조절하며 실제 주행 목표에는 기존 내비 감속 제한을 유지합니다. [자동 설정속도 안내](tesla.md#automatic-cruise-speed)를 참고하세요.
- `DisableMinSteerSpeed`: SMDPS 장착 차량의 저속 조향 제한과 관련된 차량별 설정입니다.

### 버튼·프리셋 — 16개

아래 표의 **세부 구역 제목을 누르면** 실제 코드 기준의 버튼 상태기계, 속도 단위와 적용 조건을 설명한 페이지로 이동합니다.

| 세부 구역 | 파라미터 | 용도 |
|---|---|---|
| [버튼 모드](buttons-presets.md#button-modes) | `CruiseButtonMode`, `CancelButtonMode`, `ModeLimiterSync`, `LfaButtonMode`, `PaddleMode` | 크루즈, 캔슬, MODE 리미트, LFA와 패들 버튼의 동작 지정 |
| [속도 단위](buttons-presets.md#speed-units) | `CruiseSpeedUnit`, `CruiseSpeedUnitBasic`, `CruiseButtonLongDelay` | 짧게·길게 누를 때의 속도 변경 단위와 판정 시간 |
| [버튼 테스트](buttons-presets.md#button-spam) | `CruiseButtonTest1`, `CruiseButtonTest2`, `CruiseButtonTest3` | 순정 SCC 목표속도 동기화용 버튼 메시지 값 |
| [속도 프리셋](buttons-presets.md#speed-presets) | `CruiseSpeed1`, `CruiseSpeed2`, `CruiseSpeed3`, `CruiseSpeed4`, `CruiseSpeed5` | 사용자3 모드에서 사용하는 속도 테이블 |

버튼 설정은 순정 SCC 사용 여부와 차량 버튼 메시지에 따라 체감이 크게 다릅니다. 버튼이 예상과 다르게 작동하면 사용자 모드보다 `CruiseButtonMode=0`의 일반 동작에서 먼저 확인하세요.

폭스바겐의 별도 `SET`은 현재 속도 설정, `RES`는 이전 설정속도 복원에 사용하고, `+`·`-`는 버튼 모드·속도 단위·길게 누르기 설정을 따릅니다. 오픈파일럿 종방향 제어의 수동 인게이지 버튼은 기존 물리 `SET`·`RES`로 유지됩니다.

<a id="vehicle-steering"></a>
### 차량 조향 — 67개

| 세부 구역 | 파라미터 | 용도 |
|---|---|---|
| ONNX 차선·BSD | `ShareData`, `OnnxBsdEnabled`, `OnnxLaneThreshold`, `OnnxLaneIntervalMs`, `OnnxBsdThreshold`, `OnnxBsdSmoothingMs`, `OnnxBsdIntervalMs` | 차선 종류 인식과 별도 카메라 BSD 실행 및 세부 조정 |
| 중앙 보정 | `PathOffset`, `CameraYawTrimDeg` | 레인모드 경로의 좌우 위치와 카메라 YAW 미세 보정 |
| 조향감 | `SteerActuatorDelay`, `LatSmoothSec`, `LatSuspendAngleDeg`, `CustomSR`, `SteerRatioRate` | 조향 시점, 평활화, 일시중지 각도와 조향비 |
| [Jetlink 폰 모델](jetlink.md) | `JetlinkJoinDriving` | 준비된 폰 모델이 주행 중 직진에서도 넘어갈지 (기본 1) |
| 차량 > 장치 하드웨어 | `JetlinkTransport` | 자동(0), Mac/Jetson USB 직접 연결(1), iOS 유선(2), 꺼짐(3) 선택 후 재시작합니다. 환경변수와 설정 파일이 우선합니다. USB 직접 연결은 NCM 탐색만 생략하며 HELLO 제한 시간은 유지합니다. |
| [차로 변경](lane-change.md)·자동 턴 | `LaneChangeNeedTorque`, `LaneChangeDelay`, `LaneChangeBsd`, `AtcLaneCount`, `AtcLaneChangeTime`, `AtcTurnPointShift`, `AtcGapSeek`, `LaneLineCheck`, `AutoTurnControl`, `AutoTurnControlRightLaneChange`, `AutoTurnControlSpeedTurn`, `AutoTurnControlTurnEnd`, `UseHiPass`, `VehicleNaviRouteDrive`, `VehicleNaviAtcSeparateSettings`, `VehicleNaviAtcMode`, `VehicleNaviAtcTurnSpeed`, `VehicleNaviAtcHighwaySpeed`, `VehicleNaviAtcTurnEnd`, `VehicleNaviAtcRightLaneChange`, `MapCarHeading`, `NavModelCommand` | 차로 변경 진입 조건, ATC 동작과 내비 모델 지도 기준. 우측 ATC는 연속 변경 중 새로 열린 차로에도 `LaneLineCheck`를 적용하며 이전 차선 통과 확인이 필요함 |
| 레인모드 | `LatMpcPathCost`, `LatMpcMotionCost`, `LatMpcAccelCost`, `LatMpcJerkCost`, `LatMpcSteeringRateCost`, `LatMpcInputOffset`, `UseLaneLineSpeed`, `UseLaneLineCurveSpeed`, `AdjustLaneOffset`, `LanelessCentering`, `JetlinkLaneChangeBoost`, `PocketLaneHold` | 레인모드 MPC 가중치와 차선 사용 조건, 레인리스 차선중앙 보정 |
| 고급 토크·토크 계수 | `LateralTorqueCustom`, `LateralTorqueAccelFactor`, `LateralTorqueFriction`, `LateralTorqueKpV`, `LateralTorqueKiV`, `LateralTorqueKf`, `LateralTorqueKd` | 커스텀 토크 제어 계수 |
| 고급 토크·검색 전용 | `NNFF` | 토크 조향의 신경망 피드포워드 옵션 |
| 고급 토크·조향 제한 | `CustomSteerMax`, `CustomSteerDeltaUp`, `CustomSteerDeltaDown`, `CustomSteerDeltaUpLC`, `CustomSteerDeltaDownLC` | 최대 조향 토크와 토크 변화율 제한 |

`내비 모델 지도 차량 방향`(`MapCarHeading`)은 기본값 `0`으로, 원본 방식(경로에 붙인 위치, 경로 앞뒤 50m 방향, 경로 전체)으로 그립니다. `1`은 N16 같은 내비 모델이 받는 흑백 경로 지도를 경로에 붙인 위치와 차량 진행 방향 기준으로 그리고, `2`는 거기에 더해 경로선을 차 뒤 30m부터 앞 260m까지만 그리며 차 앞 10m 경로가 차 진행 방향을 향하도록 맞춥니다. 이전 기본값 `2`가 저장된 기기는 업데이트 후 처음 켤 때 한 번 `0`으로 바뀝니다. `내비 모델 안내 명령`(`NavModelCommand`)은 기본값 `1`로, 원본처럼 다음 회전 종류·거리(47칸)를 모델에 넣고 카운트다운 뒤 0m 도착은 20m·4초(지도가 있으면 좌회전·램프 35m·6초)까지만 유지합니다. `0`은 넣지 않고 경로를 지도로만 전달합니다. 재생 평가에서 N16은 이 값을 방향 정보로 쓰지 못해 넣으면 오히려 경로가 흔들렸습니다. `2`는 NOO 입력 v0(계획 경로 모양, 현재·다음 안내, TMAP 차로 안내, 신호)를 넣으며 NOO 로 학습한 모델 전용입니다. 지금 N16 에는 쓰지 마세요. 값과 상관없이 내비나 인식기가 살아 있으면 같은 벡터를 `nooInput` 으로 5Hz 기록합니다(학습 데이터와 대조용). 기록에는 인식기 정지선·횡단보도·차선 종류도 들어가지만 모델에는 넣지 않습니다(폰 인식기가 약 1초에 한 번이라 느려서, NOO 모델이 카메라로 직접 배움). [자세한 설명](carrot-web.md#내비-지도와-목적지-검색-navigation)을 참고하세요.

`ATC 차로 수 반영`(`AtcLaneCount`)은 기본값 `0`(꺼짐)입니다. `1`이면 표준노드링크로 지금 도로의 차로 수를 알아, 3차로 이상이면 좌·우회전 ATC 차선변경을 더 일찍 시작합니다. 노드링크 파일은 업데이트 뒤 자동으로 받으며, 받기 전에는 원본과 같습니다. [동작 조건](lane-change.md#atclanecount--atc-차로-수-반영)을 참고하세요.

`ATC 회전 지점 보정`(`AtcTurnPointShift`)은 기본값 `0`(꺼짐)입니다. `1`이면 TMAP의 회전 지점 대신 차가 실제로 도는 곳을 기준으로 ATC 회전 단계·회전 감속·회전 끝을 맞춥니다. 좌회전은 10m 앞, 우회전은 7m 뒤를 회전 지점으로 봅니다. `0`은 TMAP 지점 그대로입니다. [자세한 설명](lane-change.md#atcturnpointshift--atc-회전-지점-보정)을 참고하세요.

`ATC 막힌 차로 양보 감속`(`AtcGapSeek`)은 기본값 `0`(꺼짐)입니다. `1`이면 회전 쪽 ATC 차로 변경이 사각지대 차량 때문에 2초 넘게 기다릴 때 속도를 12km/h 낮춰 옆 차를 먼저 보냅니다. [자세한 설명](lane-change.md#atcgapseek--atc-막힌-차로-양보-감속)을 참고하세요.

`하이패스 사용`(`UseHiPass`)은 기본값 `0`입니다. `1`이면 톨게이트 구간에서 ATC 강제 감속을 끕니다(앞차·커브·운전자 속도에 맡김). `0`이면 톨게이트 제한속도에 맞춰 ATC가 감속합니다.

`VehicleNaviRouteDrive`는 **vNAVI 경로주행** 스위치로 기본 꺼짐입니다. 켜면 순정 내비와 카플레이 TBT 안내를 경로 지도와 ATC에 사용합니다. 카메라·구간단속·방지턱 감속은 각 설정을 따릅니다. `VehicleNaviAtcSeparateSettings`가 꺼져 있으면 당근내비의 ATC 설정(`AutoTurnControl*`)을 따르고, 켜면 `VehicleNaviAtc*` 전용 값을 사용합니다. `VehicleNaviAtcHighwaySpeed`는 확인된 고속도로·자동차전용도로의 ATC 회전·분기 목표속도(`0`은 기존 적응형 로직)입니다.

`ONNX 차선·BSD 인식`(`ShareData`)은 장치에서 차선 종류를 계산하는 설정입니다. 시각 BSD는 상세 화면의 별도 `OnnxBsdEnabled` 설정으로 켜야 하며 기본값은 꺼짐입니다. 켜면 모델이 추정한 차로 폭이 2m 이상인 설정된 좌우 영역을 번갈아 검사하고 속도나 차로 변경 방향은 실행 조건으로 사용하지 않습니다. BSD 모델은 사각지대 위협, 근접 차량 없음, 멀거나 뒤쪽에 있는 차량을 구분합니다. `OnnxBsdEnabled`가 꺼지면 BSD ONNX 네트워크를 언로드하지만 차선 인식은 계속됩니다. 차선 인식과 스냅샷을 위해 비전 서비스와 카메라 구독은 유지되며 차량 자체 BSD에는 영향이 없습니다. 상세 화면은 기능 토글을 맨 위에 유지하고, 바로 아래의 분리된 카드에 BSD 감지영역 편집기를 표시합니다. 좌우 선택, 영상 갱신, 점 되돌리기, 점 초기화와 영역 저장만 기본 화면에 두며, 영상 왼쪽 위의 사각형 점 목록은 `1(좌)`, `1(우)` 형식으로 표시됩니다. 선택된 점이 없을 때 빈 화면을 누르면 별도 모드 없이 점이 추가되고, 확대·화면 이동·영역 전체 이동 없이 선택된 점만 이동합니다. 4개 편집 버튼 바로 아래의 좌우 2열 버튼으로 도로·와이드 카메라 영상을 팝업에서 확인합니다. 실행 상태·좌우 신뢰도·처리 성능과 6개 상세 설정은 우측 아래의 **고급 설정 펼치기/접기** 텍스트로 봅니다. 편집기는 마지막 카메라 영상 한 장을 보관하고, 영상이 없으면 흐린 기본 주행 예시 화면을 표시합니다. 영역 저장은 현재 세션에서 실제 카메라 영상을 받은 뒤에만 가능합니다. BSD는 기본값이 꺼짐이며 저장한 설정은 서비스 재시작 후에도 유지됩니다. 필요한 OpenCV는 업데이트에 포함되어 정상 시작 시 자동 준비됩니다. ShareData가 켜져 있어도 서비스는 onroad 초기화와 모델·CAN·Panda 준비가 완료되어 주행 준비 상태가 0.5초 유지된 뒤 시작합니다. 실제 크루즈 활성화는 필요하지 않습니다. Offroad에서는 종료하고 다음 onroad에서도 다시 기다립니다. [동작 조건과 세부값](lane-change.md#sharedata--onnx-차선bsd-인식)을 참고하세요.

**GPU 비교 후보:** `OnnxComputeMode`는 설정의 **주행 제어 → 차량 조향 → ONNX 차선·BSD → ONNX 연산 장치**에서 고르거나, Carrot Web의 `/xiaoge/?lang=ko` 진단 화면의 **ONNX 연산 방식**에서 고릅니다. 한 번 고르면 재부팅해도 유지되고 바로 적용됩니다. 기본값 0은 CPU, 1은 GPU FP32 테스트, 2는 10초마다 같은 입력의 CPU 추론을 추가하는 비교 진단입니다. 이 선택은 기존 5개 감지 조정값과 별도로 저장되며 CPU로 되돌릴 수 있습니다. GPU 초기화·실행 실패 시 CPU로 복귀하고 원인을 표시합니다. 모델·해상도·임계값·계산 간격은 유지하며, 실기기 감지 동등성과 기존 주행 모델 지연은 아직 확인이 필요합니다. [비교 로그와 측정 조건](lane-change.md#cpu--gpu-비교-후보)을 참고하세요.

**Jetlink 태블릿:** `OnnxComputeMode` 3은 같은 차선·BSD ONNX 모델을 Jetlink USB 연결을 통해 Jetlink 앱 기기(예: 갤럭시 탭의 Adreno GPU)에서 실행합니다. 주행 모델은 계속 NPU를 씁니다. 입력 준비와 출력 해석은 콤마가 그대로 하므로 임계값과 결과는 바뀌지 않습니다. 보조 비전(`carrot_aux_v1`)을 지원하는 Jetlink 앱과 Jetlink 주행 세션이 필요하며, 처음 사용할 때 모델을 한 번 올립니다(약 1초). 앱이 없거나, 모델을 불러오는 중이거나, 태블릿이 뜨겁거나 바쁘거나, 시간 초과인 프레임은 모드 0처럼 콤마 CPU에서 실행합니다. 진단 화면에 태블릿 장치, 왕복 시간, CPU 대체 횟수가 표시됩니다.

**Carrot 인식기 (`OnnxCarrotRecognizer`):** 기본값 `0`(끔)에서는 `ShareData`가 켜졌을 때 콤마 기본 ONNX 차선 모델(`lane.onnx`)과 시각 BSD(`v_asm`, `OnnxBsdEnabled` 켜짐 시)가 `OnnxComputeMode`에 따라 동작합니다. **주행 제어 → 차량 조향 → ONNX 차선·BSD → Carrot 인식기 (Jetlink)**(`OnnxCarrotRecognizer = 1`)를 켜면 앞 카메라가 기본 `lane.onnx`를 언로드하고 인식기 묶음(`device-inputs/recog.tar.zst.*`, 약 110MB)을 Jetlink 앱 기기에서 돌리는 Carrot 인식기로 전환합니다. 켠 상태에서 Jetlink 앱이 없거나 앱이 받지 못한 프레임에는 `lane.onnx`로 대체하지 않고 1초 쉬었다가 다시 보내며, 결과가 만료되면 차량 자체 차선 정보를 씁니다. 시각 BSD는 `OnnxBsdEnabled` 설정을 별도로 따릅니다. 이 인식기는 차선 색(흰·노랑·파랑)과 실선·점선, 횡단보도, 정지선, 도로 장애물 10종(동물·사람·봉투·공사표지·라바콘·상자·돌·포트홀·메운 포트홀·맨홀)을 함께 찾습니다. 앞 응답이 오면 바로 다음 프레임을 보내므로 빠른 기기는 거의 매 프레임, 느린 기기는 그만큼 드물게 돌립니다. 차선 색은 차가 CAN으로 주지 않을 때만 채우고, 같은 색이 세 번 이어져야 바뀝니다. 노란선 쪽으로는 기존 규칙대로 차로변경이 막힙니다. `/xiaoge/` 진단 화면의 앞 카메라 영상에 결과가 겹쳐 보입니다. Jetlink Carrot 0.9.0-carrot.68 이상이 필요합니다.

`UseLaneLineSpeed`로 레인모드를 사용하더라도 모델 속도 궤적의 시작값이 실제 차속의 70% 미만이거나 끝값이 시작값의 70% 미만이면 일시적으로 레인리스로 전환합니다. 속도 조건이 약 1초간 연속으로 정상이고 기존 차선·속도 조건도 충족해야 레인모드로 복귀합니다.

`LanelessCentering`(레인리스: 차선중앙 보정)은 레인모드를 쓰지 않고, 레인리스 주행에서 모델이 한쪽으로 치우칠 때 차선 중앙으로 살짝 당기는 보정입니다. 기본값 `0`은 꺼짐이고, `100`은 최대 횡가속을 직선 0.15m/s², 커브 0.6m/s²까지, `200`은 그 두 배까지 씁니다. 모델 경로가 약 2초 앞에서 차선 중앙과 어긋난 만큼 바로 보정하고, 남은 차량 위치 오차는 몇 초에 걸쳐 천천히 줄입니다. 30km/h 이상, 양쪽 차선이 모두 보이고(폭 2.6~4.3m), 차로 변경·회전·ATC·핸들 조작이 없고, 모델 경로 반경이 80m(양쪽 차선이 확실하면 50m) 이상일 때만 동작하며 켜질 때 1초, 꺼질 때 0.5초에 걸쳐 바뀝니다. 커브에서는 모델이 안쪽으로 붙는 만큼 바깥으로 밀어 주지만, 차가 이미 차로 중앙보다 바깥에 있으면 그쪽으로는 더 밀지 않습니다(중앙에서 0.2m 벗어나면 0). 레인모드가 동작 중이면 쓰지 않습니다. 모델이 자기 위치로 얼마나 강하게 되돌아가는지에 따라 효과가 달라지므로 `100`부터 시작하고, 여전히 치우치면 `150~200`으로 올리세요.

`JetlinkLaneChangeBoost`(Jetlink 차선변경 보강)는 기본값 `100`(사용 안 함)입니다. 폰 모델(N16·LS2-nav)이 운전하는 동안 차선변경 시작 단계에서, 모델 조향 곡률 중 길이 굽은 만큼(차선에서 구한 곡률)을 뺀 차선변경 조향분을 (설정 ÷ 100 − 1)배 더합니다. `170`이면 차선변경 조향이 1.7배가 됩니다. 서울 왕복 기록에서 폰 모델은 차선변경 첫 2초 동안 내부 모델의 55~60%만 옆으로 계획했고, 운전자가 39번 중 10번을 더 넘겨 줬습니다(내부 모델 15번 중 1번). 그래서 `170`이 내부 모델과 비슷한 정도이며, 같은 기록에 적용하면 추가 횡가속은 대부분 0.2m/s² 이하입니다. 차선이 한쪽 이상 보이고 20km/h 이상이며 핸들 조작이 없을 때만 동작합니다. 반경 150m보다 급한 커브에서는 동작하지 않고, 추가 횡가속은 최대 0.6m/s²입니다. 차선변경 시작 단계가 끝나면 초당 1.5m/s²의 속도로 사라집니다. 레인모드가 켜져 있을 때는 동작하지 않습니다.

`PocketLaneHold`(포켓차로 앞 차로 유지)는 기본값 `0`(사용 안 함)입니다. 1차로 왼쪽에 좌회전 포켓차로가 열리면 왼쪽 차선이 벌어져 차로 폭이 커지고, 모델이 벌어진 폭의 가운데(포켓 쪽)로 가려 합니다. 앞쪽 차로 폭이 지금까지 달린 폭보다 0.5m 이상 넓고 오른쪽 차선이 그 옆 차로와 나란하면, 오른쪽 차선에서 평소 폭의 절반만큼 떨어진 곳을 약 1.5초 앞에서 지나도록 오른쪽으로만 보정합니다. `100`이면 추가 횡가속이 최대 0.5m/s²입니다. 30km/h 이상, 양쪽 차선과 오른쪽 옆 차로가 보이고, 차로 변경·회전·ATC·깜빡이·핸들 조작이 없고, 내비가 왼쪽이나 유턴을 안내하지 않을 때만 동작하며, 0.3초 이상 이어질 때 시작해 초당 1m/s²로 바뀝니다. 반경 150m보다 급한 커브와 레인모드에서는 동작하지 않습니다. 서울 왕복 기록에 적용하면 193분 동안 8번 동작했고, 운전자가 핸들을 오른쪽으로 당긴 6곳 모두에서 1초 이상 먼저 동작했습니다.

`SteerActuatorDelay`는 높을수록 더 일찍 조향하도록 보상하고, `LatSmoothSec`는 높을수록 부드러워지는 대신 반응이 늦어질 수 있습니다. 두 값을 동시에 바꾸면 원인을 구분하기 어렵습니다.

`CenterToFrontRatio`는 전 차종 공통 **무게중심 비율**입니다. `0`은 차종별 기본값, `31~69%`는 지정한 비율이며 저장하면 재시작 없이 부드럽게 반영됩니다. 기본값은 현대·기아·제네시스 `40%`, 토요타·렉서스 `44%`, 마쓰다 `41%`, 폭스바겐 `45%`이며 혼다는 차종별로 다릅니다. 진입이 늦으면 소폭 증가, 초입에 파고들면 소폭 감소를 비교하되 효과는 차선 모드·차량에 따라 다릅니다. SAD·SR은 유지하고 하나씩 조절하세요. 악화되면 이전 값이나 `0`으로 복원하세요. 실제 휠베이스는 바뀌지 않으며 범위는 주행 검증 범위를 뜻하지 않습니다.

`SteerRatioRate`의 기본값 `100%`는 학습된 조향비를 그대로 적용합니다. `CustomSR=0`일 때 사용되며, 저장된 비율이 허용 범위(`30~200%`)를 벗어나면 안전하게 `100%`로 대체됩니다.

VW MEB(ID.4 포함)에도 수동 조향비와 학습 비율이 적용됩니다. `CustomSR=159`는 조향비 `15.9`를 사용하며 학습 비율보다 우선합니다. `CustomSR=0`, `SteerRatioRate=100%`로 설정하면 학습된 조향비를 그대로 사용하며, 변경은 제어 중 다시 읽어 반영합니다. 수동 조향비는 학습 자체를 중지하지 않고 제어에 사용할 값을 선택합니다.

이전에 ID.4에서 무시되던 저장값도 이제 적용됩니다. 예를 들어 `CustomSR=0`에서 저장된 비율이 `30%`이면 학습값의 `0.3배`가 사용되므로, 학습값 그대로 사용하려면 비율을 `100%`로 설정하세요.

`LateralTorqueCustom`과 `CustomSteer*` 계열은 차량의 기본 조향 튜닝과 안전 제한에 영향을 줄 수 있는 고급 항목입니다. 차종별 검증값과 복구 방법이 없으면 변경하지 마세요.

#### NNFF 토크 제어

`NNFF`는 기본값이 꺼짐인 신경망 피드포워드 옵션입니다. 켜면 조향각 제어가 아닌 차량에 토크 제어 튜닝을 사용하며, 대응 모델이 있으면 NNFF를 적용합니다. comma 자체 NNFF 지원 차종은 기존 자체 경로가 우선하고, 조향각 제어 차량에는 적용되지 않습니다.

끄면 이 NNFF 옵션을 사용하지 않으며 별도 `NNFFLite` 값은 바꾸지 않습니다. 변경은 다음 주행 시작 또는 기기 재부팅 후 적용되며, 주행 중 즉시 바뀌지 않습니다. 시작 안내 문구가 보이지 않는 것만으로 적용 여부를 판단하지 마세요.

#### 운전자 개입 후 조향 복구

현대·기아·제네시스의 조향각 제어 차량에는 기존 3번의 조합 복구가 기본 적용됩니다. 모드 선택 설정은 제거되었으며 예전에 저장한 모드 값은 사용하지 않습니다. 토크 제어 차량에는 적용되지 않습니다.

- 조향 오차와 운전자 힘의 크기·변화가 수렴하면 제한적으로 복구합니다. 수렴이 불명확하면 상승을 멈추거나 완만하게 줄입니다.
- 지속된 개입 뒤 힘이 빠르게 감소하면 급해제 복구를 우선합니다. 낮은 힘 유지가 확인되면 오차가 작을수록 빠르게, 클수록 완만하게 토크 상한을 올립니다. 두 복구의 증가량을 더하지 않습니다.
- 다시 강하게 개입하면 빠르게 양보합니다. 토크 상한이 복구되는 동안 손이 개입 기준(`steeringPressed`)의 60%를 넘는 힘으로 명령과 반대로 밀면 똑같이 빠르게 양보하지만, 미는 동안만 그렇습니다. 0.025초까지의 짧은 힘에는 양보하지 않습니다. 손이 빠지면 양보한 만큼을 초당 90씩 되돌립니다(최대 250). 복구 중에 손 힘이 어느 쪽으로든 60%를 한 번이라도 넘었으면, 그런 힘이 2초 동안 없어야 복구가 끝납니다. 그때까지는 이런 손에 계속 양보합니다. 전에는 한순간의 힘에도 상한이 최소로 떨어졌고, 돌아오는 데 2초쯤 걸렸습니다. 목표 조향각과 기존 조향각 제한은 유지합니다.

힘 센서의 추세는 손 접촉 해제나 운전자의 인계 동의를 뜻하지 않습니다. 기존 `steeringPressed` 판정과 운전자 감시는 그대로이며, 기본 적용이 모든 차량에서 동일한 조향감을 보장하지는 않습니다.

### 속도·감속

아래 표의 **세부 구역 제목을 누르면** 카메라 감속 계산, 제한속도 연동과 커브·신호 로직을 설명한 페이지로 이동합니다.

| 세부 구역 | 파라미터 | 용도 |
|---|---|---|
| [과속카메라](speed-deceleration.md#speed-camera) | `AutoNaviSpeedCtrlMode`, `AutoNaviSpeedCtrlEnd`, `VehicleNaviSpeedCtrlEnd`, `AutoNaviRearCameraHoldDistance`, `AutoNaviSpeedDecelRate`, `AutoNaviSpeedSafetyFactor`, `AutoNaviCountDownMode`, `VehicleNaviCanControl`, `VehicleNaviSchoolZoneControl`, `VehicleNaviDecelCancel`(`VehicleNaviDecelCancelBox`, `VehicleNaviDecelCancelMobileZone`, `VehicleNaviDecelCancelBump`, `VehicleNaviDecelCancelUnknown`, `VehicleNaviDecelCancelEarlyWarning`), `VehicleNaviSectionAvgControl`, `VehicleSpeedCameraControlMode`, `VehicleSpeedCameraDistanceTime` | 안전운전 이벤트의 대상, 후면단속 통과 후 유지, 순정 카메라 거리 연결·가상거리, EV4 카메라·방지턱 지원과 평균속도 검증 상태, PV5 단속 상태에 따른 카메라 유지·해제와 구간단속 제한속도 유지, 감속 시점과 목표 속도 |
| [도로 제한속도](speed-deceleration.md#road-speed-limit) | `AutoRoadSpeedLimitOffset`, `AutoRoadSpeedAdjust`, `AutoSpeedUptoRoadSpeedLimit` | 도로 제한속도에 맞춘 목표 속도 조절 |
| [과속방지턱](speed-deceleration.md#speed-bump) | `AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, `AutoNaviSpeedBumpEndDistance`, `AutoNaviSpeedBumpShakeRelease` | 방지턱 감속 완료 시점, 통과 속도, 조기 종료 거리와 흔들림으로 바로 해제 |
| [커브·턴](speed-deceleration.md#curve-turn) | `AutoCurveSpeedFactor`, `AutoCurveSpeedLowerLimit`, `AutoCurveSpeedTurnLowerLimit`, `TurnSpeedControlMode`, `MapTurnSpeedFactor`, `ApplyModelSpeed` | 곡률·남은 거리 기반 감속, 회전 완화 확인 후 빠른 복구와 경로 턴 속도 |
| [순정 내비 커브·분기](#vehicle-navi-curve) | `VehicleNaviCurveControl`, `VehicleNaviCurveMppControl`, `VehicleNaviRampCurveControl`, `VehicleNaviCurveSpeedFactor`, `VehicleNaviCurveCtrlEnd`, `VehicleNaviJunctionAssist` | CAN-FD 순정 내비 곡률로 커브 감속, 진출 램프 커브, 분기·합류 앞 가속 제한(시험, 기본 꺼짐) |
| [신호감지](speed-deceleration.md#traffic-light) | `TrafficLightDetectMode`, `ModelVSignalDecel`, `TrafficStopDistanceAdjust`, `TrafficStopGap` | 신호 정지·출발 감지, 정지 위치 및 정지차 기준 자동 보정 |

`AutoNaviSpeedCtrlMode`는 `0` 미사용, `1` 과속카메라, `2` 과속카메라+방지턱, `3` 과속카메라+방지턱+이동식카메라입니다.

과속카메라 메뉴에서 외부 내비(`AutoNaviSpeedCtrlEnd`)와 순정 내비(`VehicleNaviSpeedCtrlEnd`)의 감속 완료 시간을 각각 3~20초로 설정합니다. 외부 내비의 유효한 단속·주의 정보가 우선입니다. 안내 앱이 연결된 상태에서도 이 정보가 없고 차량 카메라 감속 조건을 만족하면 순정 내비 시간을 사용합니다. 경로 안내는 외부 앱에 그대로 남을 수 있습니다.

`VehicleSpeedCameraControlMode=2`는 차량 수신 카메라의 실제 감속이 시작된 뒤 새로 가속페달을 밟으면 현재 이벤트를 무시하려는 의사로 판단합니다. 감속구간에서 가속으로 도달한 최고속도를 하한으로 유지하고 이벤트가 끝나면 초기화하며, 감속 전부터 계속 밟은 입력은 오버라이드를 시작하지 않습니다.

`AutoNaviSpeedDecelRate`의 기본값은 `120`(1.20m/s²)이며, 값이 낮을수록 더 먼 거리에서 감속을 시작합니다. 기존 저장값은 업데이트만으로 변경되지 않습니다. `AutoNaviSpeedSafetyFactor`는 감속 목표에 적용하는 제한속도 비율입니다. 감속이 이상하면 값부터 바꾸지 말고 이벤트 종류, 제한속도와 남은 거리가 정상 수신되는지 먼저 확인하세요.

`TrafficLightDetectMode`는 `0` 미사용, `1` 정지만 감지, `2` 정지와 출발을 모두 감지합니다. 모델 판단에 의존하므로 운전자가 항상 직접 확인해야 합니다.

<a id="vehicle-navi-curve"></a>
`VehicleNaviCurveControl`(순정 내비 커브 감속)은 외부 내비가 연결되지 않았을 때 CAN-FD 순정 내비가 보내는 경로 곡률(0x094/0x4BA·0x4B7, 램프 0x098/0x4B0, 분기 0x09A/0x4BF)로 커브 앞에서 감속합니다. 기본값 `0`은 꺼짐입니다. 순정 링크 등급이 고속도로·IC·JC(1~3)일 때만 동작하고, 목표 속도는 외부 내비와 같은 커브 표에서 반경으로 찾은 속도 × `VehicleNaviCurveSpeedFactor`(기본 100%, 50~300%)이며 `AutoCurveSpeedLowerLimit`보다 낮추지 않고 커브 끝까지 유지합니다. `VehicleNaviCurveCtrlEnd`(기본 3초)는 커브 지점 몇 초 전까지 감속을 마칠지입니다. `VehicleNaviCurveMppControl`(기본 켜짐)은 경로 안내가 없을 때(가장 유력한 경로)에도 감속하고, `VehicleNaviRampCurveControl`(기본 켜짐)은 순정 TBT 안내가 그 출구를 가리키거나, 다른 안내가 없을 때 600m 이내 출구 방향 깜빡이 하나만 켰을 때 램프 커브도 감속 대상에 넣고, 6초 동안과 출구 진입 뒤 경로 리셋 때도 유지합니다. `VehicleNaviJunctionAssist`(기본 꺼짐)는 분기·합류 300m 이내, 36km/h 초과, 가속 페달을 밟지 않을 때 최대 가속을 0.8m/s²로 제한합니다. 외부 내비가 연결되어 있으면 둘 다 동작하지 않으며, 커브 경로 리셋은 과속카메라·방지턱 이벤트에 영향을 주지 않습니다. 실차 검증 전 시험 기능입니다.

### 크루즈·차간 — 36개

아래 표의 **세부 구역 제목을 누르면** 실제 코드 기준의 계산 방식, 값의 방향과 주의사항을 설명한 페이지로 이동합니다.

| 세부 구역 | 파라미터 | 용도 |
|---|---|---|
| [가속 성향·드라이브 모드](cruise-gap.md#driving-mode) | `MyDrivingMode`, `MyDrivingModeAuto` | 연비, 안전, 일반, 고속 모드와 자동 전환 |
| [가속 성향·속도별 가속값](cruise-gap.md#acceleration-table) | `CruiseMaxVals0`, `CruiseMaxVals1`, `CruiseMaxVals2`, `CruiseMaxVals3`, `CruiseMaxVals4`, `CruiseMaxVals5`, `CruiseMaxVals6` | 속도 구간별 최대 가속 성향 |
| [정차·재출발](cruise-gap.md#stop-resume) | `StopDistanceCarrot`, `StoppingAccel`, `VEgoStopping`, `AChangeCostStarting` | 정지 위치, 정지 진입과 재출발 특성 |
| [가감속 튜닝](cruise-gap.md#longitudinal-tuning) | `LongTuningKpV`, `LongTuningKiV`, `LongTuningKf`, `LongActuatorDelay` | 레이 EV 콤마페달은 저장 게인 적용; 그 외 현기차 `100/0/100`, 토요타·렉서스 `0/0/100` 고정·숨김; VW MEB(ID.4 포함)는 저장 게인 적용 |
| [차간거리](cruise-gap.md#following-gap) | `TFollowGap1`, `TFollowGap2`, `TFollowGap3`, `TFollowGap4`, `DynamicTFollowLC`, `SpeedTFFactor`, `TFollowDecelBoost` | 차간 단계별 시간, 정상 선택 앞차 기준 차로 변경 완화와 감속 여유(기본 0%) |
| [추종응답성](cruise-gap.md#lead-response) | `LeadAccelResponse`, `LeadAccelResponseTF1`–`LeadAccelResponseTF4` | 모든 차간 단계의 앞차 출발·가속 추종과 접근 반응 |
| [당근 크루즈](cruise-gap.md#carrot-cruise) | `CruiseEcoControl`, `CruiseCoastingPercent`, `CarrotCruiseMode`, `ParallaxLaneAssist`, `CarrotCruiseDecel`, `CarrotCruiseAtcDecel` | 연비 제어, 진입 기준속도를 고정하는 코스팅 여유(기본 0%: 기존 제어), 당근 크루즈 감속 특성. 모드 2·3의 차로 변경·조향 개입 시 기본 조향 복귀 |

<a id="stop-go-assist"></a>
`StopGoLongAssist`(정차·출발 롱컨 보정)는 기본값 `0`(꺼짐)입니다. `1`은 차간 안쪽에서 느린 앞차에 다가갈 때 차간을 최대 0.3초 늘리고(45km/h 이하, 65km/h까지 서서히 줄어듦), 3m/s 미만에서 정지한 앞차 뒤 제동이 약하면 정지 거리에 맞춰 최대 -1.5m/s²까지 보강하며, CAN-FD 차량에서 정지 후 SCC의 정차 유지 확인 없이 차가 다시 움직이면 -0.5m/s² 제동을 요청합니다. `2`는 여기에 더해 정지 후 3초 이내에 레이더 앞차가 출발하면(속도 차 0.3m/s, 가속 0.1m/s², 거리 2.5m 초과) 정지 거리를 기다리지 않고 최대 1.2m/s²로 바로 출발합니다. 신호 정지·빨간불·E2E 정지 중에는 출발 보정을 하지 않습니다. `3`은 정지한 앞차 뒤 2m/s 이하에서 감속을 부드럽게 풀어 조금 더 가까이(앞차와 최소 2.5m) 설 수 있습니다. `StopGoStopStrength`·`StopGoStartStrength`(0~10, 기본 5 = 위 기준값)는 정지 보정(추가 차간 0.06~0.6초, 제동 보강 상한 -0.7~-2.5m/s²)과 출발 보정(0.4~2.2m/s², 플래너 가속 상한 이내)의 세기이며 `0`은 해당 보정만 끕니다. 가속·브레이크 페달, 소프트 홀드, 차로 변경 중에는 동작하지 않습니다. 실차 검증 전 시험 기능입니다. 세 설정은 이 브랜치 전용 [Joongyu Lab](#joongyu-lab) 메뉴의 크루즈·속도에 있습니다.

<a id="virtual-shift"></a>
`VirtualShiftTest`(가상 변속 모드)는 기본값 `0`(꺼짐)인 시험 기능입니다. 카메라 SCC로 롱컨을 하는 CAN-FD 차 가운데 회생 패들 신호가 `0x1CF`인 차에서만 동작하며, 회생제동은 i-PEDAL로 둡니다. `1`에서 좌우 회생 패들을 함께 0.5초 누르면 엔진 모드가 켜지고, 다시 0.5초 누르면 꺼집니다. 켜지면 D(자동)로 시작합니다. D에서는 속도와 페달에 맞춰 가상 기어가 저절로 바뀌고 C4 화면에 `D1`, `D2`처럼 표시됩니다. 두 패들을 함께 짧게 누르면 D와 수동이 바뀝니다. 오른쪽 패들은 한 단 올리고 왼쪽 패들은 내립니다. D에서 한쪽 패들을 누르면 잠깐 수동이 되고, 10초 동안 누르지 않거나 차가 서면 D로 돌아갑니다. 어느 단에서나 켤 수 있고 단을 바꿔도 유지됩니다. P·N단에서는 가속 페달을 밟은 만큼 공회전 회전수와 소리가 레드라인까지 올라갑니다. D·R단에서 밟으면 차가 움직이므로 화면의 글자(`P`·`N`)를 먼저 확인하세요. 기본 기어비는 아반떼 N 8단 습식 DCT입니다. 엔진 모드에서 C4 주행 화면의 위 상태 줄과 왼쪽 속도 칸은 회전수 막대, 기어(D단이 아니면 `P`·`R`·`N`), 속도로 바뀌고 경고는 그 위에 표시됩니다(C3·C3X 화면은 그대로). 크루즈가 꺼져 있으면 화면과 소리, 아래에 적은 레드라인의 속도 제한만 바뀝니다. 크루즈가 켜져 있으면 [당근크루즈](cruise-gap.md#carrot-cruise)처럼 스스로 가속하지 않고, 발을 떼면 가상 엔진 회전수에 비례해 0.2~1.5m/s²로 감속합니다. 앞차·신호 때문에 더 줄여야 할 때는 그만큼 더 줄입니다. 패들로 변속하면 콤마가 크루즈 신호를 패들을 누른 동안과 그 뒤 0.1초(0.3초 넘게 눌렀으면 0.3초) 끊고, 차가 자체 회생으로 잠깐 바뀌면서 덜컥합니다. 앞차·신호 때문에 오픈파일럿이 0.5m/s² 이상 줄여야 하거나(한번 그렇게 되면 0.3m/s²보다 약해질 때까지) 추돌 경고가 뜨면 패들은 가상 기어만 바꾸고 제동은 끊지 않습니다. 이때 변속 모드 `1`의 내림 변속은 대신 0.2초 동안 1.2m/s² 더 감속합니다(20km/h 위에서, 합쳐서 3m/s²까지. 이미 그보다 세게 줄이고 있으면 그대로 둡니다). 패들을 누른 사이에 그렇게 되면 바로 제동으로 돌아갑니다. 변속을 느끼는 방식은 `VirtualShiftFeel`로 고릅니다. 출발할 때 1단에서는 클러치가 미끄러지는 것처럼 페달을 밟은 만큼 회전수가 먼저 오르고, 바퀴가 따라오면 붙습니다. 엔진 모드에서는 패들이 가상 변속에만 쓰입니다. Panda가 차에는 패들을 누르지 않은 것으로 전하므로, 차의 회생 단계가 바뀌지 않고 왼쪽 패들을 길게 당겨도 차가 더 세게 감속하지 않습니다. 더 줄이려면 브레이크를 밟으세요. 회생 단계는 엔진 모드를 켜기 전에 맞추세요. 이 설정이 켜져 있으면 Panda가 계기판의 패들 경고도 바로 지우지만, 드물게 잠깐 보일 수 있습니다. 설정을 처음 켰을 때는 다음 시동부터 이렇게 됩니다. 가속 페달을 밟은 채 6,700rpm에 닿으면 바늘이 거기서 멈춥니다. 6,500rpm 아래로 내려가거나, 기어를 올리거나, 발을 뗄 때까지 콤마가 크루즈 신호를 끊고(페달이 절반보다 깊으면 6,200rpm부터) 차의 속도 제한(MSLA)을 그때 속도로 켜서 더 빨라지지 않게 합니다. 끝나면 콤마가 다시 끕니다. 핸들의 주행 보조 버튼을 길게 누른 것과 같은 신호이므로 계기판에 속도 제한이 표시됩니다. 32km/h 아래에서는 켜지 않습니다. 차가 이 기능을 넘겨줄 만큼 페달을 깊게 밟으면 제한은 풀립니다. 시험 기능이라 힘이 얼마나 빨리 끊기는지는 아직 확인하지 못했습니다. 제한이 남아 있으면 주행 보조 버튼을 길게 눌러 끄세요. 엔진 모드에서 켜져 있던 크루즈가 브레이크로 풀리면, 브레이크를 떼고 D단에서 20km/h 이상일 때 저절로 다시 켜집니다. 취소 버튼으로 끈 크루즈는 다시 켜지지 않습니다. 엔진 모드에서는 크루즈가 켜지고 꺼질 때의 알림음과 계기판의 HDP 글자가 나오지 않습니다. 경고음은 그대로 나옵니다. 엔진 모드를 끄면 설정 속도는 그때 속도가 됩니다. 설정을 꺼도 꺼지고, 시동을 걸 때는 항상 꺼져 있습니다. 이 설정이 켜져 있으면 [패들시프트모드](buttons-presets.md#button-modes)가 한쪽 패들에 0.2초 늦게 반응합니다. 엔진 모드가 켜져 있는 동안에는 운전자 감시와 C4의 눈 그림이 꺼지고, 모드가 끝나면 저절로 돌아옵니다. 오픈파일럿이 조향하고 있어도 주시 경고가 없으므로 앞을 보는 것은 운전자의 몫입니다.

`VirtualShiftFeel`(변속 모드)은 변속을 느끼는 방식이며 기본값은 `1`이고 달리는 중에도 바로 바뀝니다. `1`은 D에서 단이 올라갈 때 크루즈 신호를 0.2초 끊습니다. `2`는 페달을 밟은 채 올리면 0.2초 동안 지금보다 1.5m/s² 큰 가속(최대 2.0m/s²)을 요청하고, 발을 떼고 패들로 내리면 0.2초 동안 1.2m/s² 더 감속합니다. 오픈파일럿이 앞차·신호 때문에 제동하고 있을 때는 `2`에서 더하지 않습니다. 차가 페달보다 큰 가속을 받아 주는지는 아직 확인하지 못했습니다. 밀어 주기는 발을 떼거나 브레이크를 밟는 즉시, 또 앞차가 가깝거나 100km/h를 넘으면 끝납니다. `3`은 변속할 때 0.15초, 레드라인에서는 끊어서 핸들을 떨게 합니다. 차선이탈 경고와 같은 진동이라 헷갈릴 수 있고, 차의 경고 방식에서 핸들 진동이 꺼져 있으면 느껴지지 않을 수 있습니다. `1`과 `2`는 크루즈가 켜져 있을 때만, `3`은 꺼져 있어도 느껴집니다.

`VirtualShiftRange`는 D가 쓰는 회전수 영역이며 `0`은 에코(1,050~4,500rpm), `1`은 일반(1,200~6,000rpm, 기본값), `2`는 스포츠(1,800~6,600rpm)입니다. 페달을 살짝 밟으면 낮은 회전수에서 올리고, 깊게 밟을수록 높은 회전수까지 씁니다(에코: 30%에서 약 1,860rpm, 50%에서 2,330rpm, 끝까지 4,500rpm). 엔진 모드에서 차간 버튼을 길게 누르면 차례로 바뀌고, 이때 당근 주행 모드는 바뀌지 않습니다. `VirtualShiftGears`는 1~8단 기어비와 종감속 두 개(1·2·5·6단용, 3·4·7·8단용)를 쉼표로 이은 값입니다. 없는 단은 `0`이고, 종감속이 하나인 차는 같은 값을 두 번 씁니다. 비어 있거나 단이 올라갈수록 작아지지 않으면 아반떼 N 값을 씁니다. `VirtualShiftTone`은 엔진 소리의 팝콘·저음·거친 소리를 0~100으로 이은 값이고 기본은 `50,50,50`입니다. 팝콘은 세게 밟아 회전수를 올린 뒤 발을 뗄 때만 나며, 에코에서는 나지 않고 일반에서는 작습니다. 세 설정 모두 Carrot Web의 도구 > 가상 변속 모드에서 바꿉니다.

엔진 소리(`VirtualShiftSound`), 소리 나올 곳(`VirtualShiftOutput`)과 연결할 차(`CarAudioAddress`)는 설정 메뉴가 아니라 [Carrot Web 도구](carrot-web.md#virtual-shift)에서 고릅니다.

[당근크루즈모드](cruise-gap.md#carrot-cruise) 0은 기존 방식입니다. 모드 3에서는 [LFA버튼작동모드](buttons-presets.md#button-modes)를 2로 설정한 뒤 LFA를 짧게 눌렀다 떼세요. 콤마4의 회색 **Carrot**은 대기 중이라는 뜻입니다. 일반 크루즈는 별도로 켜야 하며, 당근파일럿이 가감속을 제어하고 신호 정지나 회전 안내 등 조건이 맞아 Parallax가 작동하면 녹색으로 바뀝니다.

NOO v8의 모드 3에서는 회색 대기 표시 중에도 두 모델과 레이더의 감속 판단이 일치하면 선행차 감속을 보조할 수 있습니다. 별도 설정은 없습니다. V4.4.7의 고속 차로 중앙 보정은 Parallax 조향이 허용될 때만 작동합니다. 모드 1과 감속 전용 구간에서는 적용되지 않습니다. [모델 변경 창](carrot-web.md)에서 버전과 주의 사항을 확인하세요.

`MyDrivingMode`는 `1` 연비, `2` 안전, `3` 일반, `4` 고속 모드입니다. 고속 모드는 신호 감지를 무시하고 가속 성향을 높이므로 모드 이름만 보고 선택하지 말고 설명을 확인하세요.

앞차 반응은 연비에서 최대 2로 제한하며 안전·일반·고속은 선택값을 유지합니다. 공통값과 TF별 반응을 먼저 선택한 뒤 적용하고 낮은 값과 0은 올리지 않습니다. TF 배율은 연비 ×1.1·안전 ×1.2를 유지하며 모드 여유는 복귀 때 서서히 줄입니다. 자동전환은 정지 접근·지속 서행에서 안전을 선택합니다. 정지 접근이 아니며 앞차 가속도가 1.0m/s² 초과로 약 0.5초 유지되면 일반/연비로 복귀하고, 그 외에는 흐름 회복 3초 또는 앞차 없이 15km/h 이상 주행 4초를 확인합니다.

`CruiseGapLevels`(갭 단계 수)는 버튼 순환을 2단계부터 차량 최대 단계까지 줄일 수 있으며 기본값은 차량 최대 단계입니다. 2는 TF1·TF2, 3은 TF1~TF3을 사용합니다. 다음 갭 버튼 조작부터 적용하며 사용하지 않는 TF·추종응답성 값은 보관합니다. openpilot 가감속 제어에 적용합니다.

`TFollowGap1`~`TFollowGap4`는 저장값에 `0.01초`를 곱한 시간 간격입니다. 값을 줄이면 선행차와 가까워집니다. 앞차 가속 추종은 `LeadAccelResponse`로 조절합니다. 1~3은 완만한 반응, 4는 빠른 추종, 5는 최대 추종이며 감속 시작 거리를 별도로 기억해 차간을 늘리지는 않습니다.

`LeadAccelResponse`: 앞차가 출발하거나 속도를 높일 때 따라가는 반응을 조절합니다. 낮을수록 차간을 천천히 좁히고, 높을수록 빠르게 따라갑니다. 0은 가속 반응 강화를 끄고, 5는 가장 적극적으로 따라가는 시험 단계입니다. 자세한 동작은 [추종응답성 설명](cruise-gap.md#lead-response)을 확인하세요. 추가 여유의 유지 조건은 TF 거리(속도×TF＋정지거리)의 1.2배까지 적용하고, 1.2~1.5배에서 점차 해제합니다. 1.5배 이상에서는 앞차 속도와 관계없이 여유를 회수합니다.

`SpeedTFFactor`는 선택한 기본 TF에 속도별 선형 배율을 적용합니다. 10은 변화 없음, 20은 100km/h에서 2배입니다. 단계별 `LeadAccelResponseTF1`~`TF4`는 -1이면 공통값, 0~5이면 해당 반응을 사용합니다. 반응 4~5도 속도 배율을 유지합니다. 주행 화면의 거리 바는 동적 보정이 반영된 추종 목표거리를 m로 표시합니다.

감속 미리보기는 반응 단계와 별도로 동작합니다. 상대 가속도가 줄거나 앞차가 레이더·비전 사이에서 전환되거나 사라져도, 제어 중에는 남은 보정을 점진적으로 해제합니다. 가속·브레이크 페달 개입이나 종방향 제어 종료 시에는 초기화합니다.

`LongTuning*`, `LongActuatorDelay`는 openpilot이 가감속을 제어하는 차량에서 직접적인 영향을 줄 수 있는 고급 항목입니다. 차량 식별로 확인된 레이 EV 콤마페달에서는 세 게인을 표시하고 저장값을 속도 PID에 적용합니다. 그 외 현대·기아·제네시스에서는 `LongTuningKpV`, `LongTuningKiV`, `LongTuningKf`가 안전값 `100/0/100`으로 고정되어 설정 화면에 나오지 않으며, 토요타·렉서스는 전용 보정기 앞의 중복 보정을 막기 위해 공통 게인을 `0/0/100`으로 고정·숨깁니다. 순정 ACC 차량에서는 관련 없는 항목도 있습니다.

`StoppingAccel`(정지시작가속도)은 기본 `-50`, 범위 `-100~-50`, 변경 단위 `10`으로 다시 조정할 수 있습니다. 저장값에 0.01을 곱한 가속도를 사용하며, 제어에서도 범위를 제한합니다. 기존 정지 진입·감속 방식과 차종별 소프트홀드를 사용하고 변경은 약 1초 안에 반영됩니다. [정차·재출발](cruise-gap.md#stop-resume)을 참고하세요.

`VEgoStopping`(정지출발민감도)은 범위 `10~100`, 기본 `50`이며, `10`은 `0.10m/s`입니다. 기존의 `10` 미만 저장값은 자동으로 `10`으로 올리고, 주행 중에도 같은 최저값을 적용합니다.

현대·기아 CANFD 오픈파일럿 종방향 제어에서는 StopReq를 켜는 첫 프레임부터 aReqRaw·aReqValue를 0으로 보내므로, 이 설정은 StopReq 유지 중 송신 가속도를 바꾸지 않습니다. 자동 해제·재시도는 제거되었습니다.

## 차량·하드웨어

차량·하드웨어에는 26개 항목이 있고, 그중 운전자 감시 예외 설정은 검색으로만 나옵니다. 차종, 하네스와 기기 하드웨어 구성을 결정하므로 화면 표시 설정처럼 시험 삼아 켜면 안 됩니다.

| 중분류 | 파라미터 | 용도 |
|---|---|---|
| 현대·기아 | `HyundaiCameraSCC`, `IsLdwsCar`, `HapticFeedbackWhenSpeedCamera`, `NaviLimitDisplay` | SCC 연결 방식, LDWS 차량, 계기판 AUTO 녹색 표시(카메라 구간 햅틱은 지금 효과 없음) |
| CANFD·HDA | `CanfdHDA2`, `HyundaiCanfdClusterDirectTx`, `CanfdDebug`, `HDPuse`, `CcncClusterDisplay` | HDA2 차량, 계기판 직접 송신, CAN FD 디버그·HDP 기능과 CCNC 계기판 표시 옵션 |
| 레이더 | `EnableRadarTracks`, `RadarTrackFlip`, `EnableCornerRadar`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity` | SCC·전방 레이더(지원되는 Bosch passive 수신 포함), 전방 트랙 좌우 보정, 코너 레이더와 당근레이더 처리·컷인 감도 |
| 운전자 모니터링 | `DriverMonitoringEnabled`(검색 전용), `DriverMonitoringMode`, `CarrotVisionEnabled`, `MuteDoor`, `MuteSeatbelt` | 운전자 모니터링과 일부 차량 경고음 처리 |
| 차량 보조 | `MaxAngleFrames`, `SpeedFromPCM` | 최대 조향각 관련 프레임과 순정 SCC 속도 제어 방식 |
| 기기 하드웨어 | `CommaPedalEnabled`, `HardwareC3xLite`, `JetlinkTransport` | ACC 미장착 차량의 Comma Pedal 허용 설정, C3X Lite 하드웨어 구성, 외부 연산 장치 연결 방식 |

`CanfdBvmView`(계기판 사각지대 카메라)는 CAN-FD 차량에서 0x400(SVM_STATUS)을 순정과 같은 5Hz로 보내 계기판에 후측방 카메라를 띄웁니다. 차가 보내는 0x400을 받은 바로 뒤에 보내 두 신호가 부딪히지 않게 하고, 차가 보내지 않으면 자체 5Hz로 보냅니다. `0` 끔(기본, 재부팅하면 `0`으로 돌아감), `1` 왼쪽, `2` 오른쪽, `3` 순정 표시값 7, `4` 좌우 번갈아(`CanfdBvmAltTime`, 0.1초 단위, 기본 1.0초, 최소 0.2초), `11~16`은 순정 값 1~6을 그대로 보냅니다(1~3 왼쪽, 4~6 오른쪽). `CanfdBvmReverse`는 후진(R)에서 `1` 왼쪽, `2` 오른쪽을 우선 표시합니다. 판다는 값 1~7만 통과시키고, ECAN이 bus 1인 HDA2 하네스에서는 보내지 않습니다. 순정 SVM이 같은 ID를 보내는 차량이 있으므로 이상 표시나 경고가 생기면 `0`으로 되돌리세요. 판다 안전 코드가 바뀌어 업데이트 후 판다 펌웨어가 갱신됩니다. 세 설정은 이 브랜치 전용 [Joongyu Lab](#joongyu-lab) 메뉴의 [CAN-FD] 사각지대 카메라에 있습니다.

> [!CAUTION]
> `HyundaiCameraSCC`, `CanfdHDA2`, `EnableRadarTracks`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity`, `SpeedFromPCM`은 잘못 설정하면 차량 인식, SCC, 레이더와 가감속 동작이 달라질 수 있습니다. 차종, 연식, HDA 구성, 하네스 연결 위치와 순정 ACC 사용 여부를 확인한 뒤 변경하세요.

- `HyundaiCameraSCC`: 현대·기아 차량의 롱컨, 크루즈 동기화와 CAN FD 배선 구성에 따라 모드가 달라집니다.
  CAN-FD CameraSCC에서 캐럿 롱컨과 코너레이더가 켜져 있으면, 정상 CAN·D단·브레이크 해제·시속 10.8km 초과 조건에서 꺼진 순정 SCC MAIN을 주기적으로 켜도록 요청합니다. AutoEngage와 캐럿 크루즈 활성 여부에 관계없이 적용하며, MAIN이 이미 켜져 있으면 이 경로의 추가 요청은 끝납니다. SET·재출발 요청에는 기존 캐럿 크루즈 활성 조건이 적용됩니다. CAN-FD CameraSCC에서 캐럿 롱컨을 사용하는 경우 계기판용 순정 SCC MAIN 상태와 캐럿의 활성 선택을 분리해 처리합니다. 조향 활성은 AutoEngage 초기 설정과 기존 운전자 버튼 설정을 따릅니다.
  설정이 `0`이고 차량에 카메라 SCC가 적용되지 않은 상태에서, 이번 onroad의 카메라 버스(bus2, 다중 Panda에서는 해당 카메라 버스)에서 `SCC_CONTROL`(CAN-FD) 또는 `SCC12`(일반 CAN)를 수신하면 CAN 오류 화면에 **CameraSCC 설정을 켜 주세요** 안내가 표시됩니다. 수신 이력에 따른 설정 확인 안내이며 모든 CAN 오류의 원인을 확정하지는 않습니다. 설정을 자동 변경하지 않으며, 기존 제어 해제와 진입 차단은 유지됩니다. 정차 후 차량·배선에 맞는 모드를 설정하고 다음 onroad에서 확인하세요.
- `NaviLimitDisplay`는 기본으로 꺼져 있습니다. 변경 후 재시작하세요. 일반 CAN 현대·기아 차량에서 카메라 SCC와 오픈파일럿 종방향 제어를 사용하고 순정 계기판에 `AUTO`가 표시될 때 적용됩니다. 운전자 설정속도와 표시속도가 순정 내비 제한속도에 맞으면 `AUTO`와 숫자가 녹색으로, 카메라 감속 중에는 `AUTO`만 녹색으로 표시됩니다. 설정속도가 제한속도와 맞는 동안에는 카메라 감속 점멸 없이 녹색을 유지하며, 그 밖의 감속 점멸과 운전자 경고는 그대로입니다.
  - 호환되는 4바이트 `LFAHDA_MFC`, `SCC11`, `Navi_HU`가 필요합니다. CAN-FD, mph, 다른 신호 형식에는 적용되지 않습니다. 순정 AUTO가 꺼지거나 신호가 오래되면 기존 표시로 돌아갑니다. 가감속과 조향은 바뀌지 않습니다.
- `CanfdHDA2`: HDA2 차량에서만 활성화합니다.
- **계기판 CAN 직접 송신** (`HyundaiCanfdClusterDirectTx`): 현대·기아·제네시스 CAN-FD CameraSCC 차량에서 간헐적인 계기판 경고가 발생할 때 기존 직접 송신 방식과 비교하는 설정입니다. 모든 차량에서 기본 꺼짐이며 증상 차량에서 직접 켭니다. 변경 후 기기를 재부팅해야 적용됩니다. 이 설정을 지원하는 Panda 펌웨어가 필요하며, 경고 원인 해결이 검증된 것은 아닙니다.
### 깜박이 제어

수동 차선변경 감지에서 순간적인 차로 폭 오류는 마지막 유효 관측부터 0.15초 이내에 정상 관측이 돌아올 때 기존 추적을 이어갑니다. 송신 단계는 감지 단계가 확정한 차선 판단을 사용합니다. [자세한 동작](lane-change.md)

설정 > 차량·하드웨어 > 깜박이 제어 > 출력 장치에는 일반 CAN 현대·기아 차에서 쓰는 `ClassicCgwBlinker`, `ClassicCgwBlinkerTest`가 있습니다. 자동 점등(`AutoBlinkerControl`, `ManualLaneChangeIndicator`, `ManualTurnIndicator`, `ModelDesireIndicator`, `ModelPathIndicator`), Kick(`CanfdBlinkerKick`과 그 세부 설정), 레버 동작(`BlinkerLatchedTurn`, `LeverTurnIntent`, `LaneChangeLeverWait`), 차선변경 보류(`TunnelLaneChangeHold`, `RoundaboutLaneChangeHold`)는 이 브랜치 전용 [Joongyu Lab](#joongyu-lab) 메뉴의 방향지시등 설정에 있습니다.

**Turnlight 자동** (`CanfdBlinkerKick`)은 깜빡이 없이 핸들로 차선(노란 차선 제외)을 넘기 시작하면 그쪽 깜빡이를 약 1초 켭니다(D단). `CanfdBlinkerKickModelMode`가 1이 아니면 리모컨·앱·음성·내비 차로변경이 시작될 때도 켜고, CAN-FD 차에서는 내비 좌·우회전 안내(약 43~60 m 전)부터 회전이 끝날 때까지 켜 둡니다(횡제어 사용 중, 신호 대기 중에도 유지, 레버·CANCEL·D단 이탈 때 그 회전은 끔). 깜빡이가 이미 켜져 있을 때, 터널·회전교차로 차로변경 보류 중, 크루즈 취소 래치 중, 레버 조작 중, 트레일러 연결 중에는 켜지 않습니다. 이 램프는 운전자 깜빡이처럼 읽히므로(joongyu01/carrot-wip-dev와 같음) 짧게 켭니다. ECAN의 SPAS 0x165(24바이트)·0x16A(32바이트)와 레버 0x3C1 또는 0x417(각 8바이트)가 확인된 카메라 SCC CAN-FD 차량에서 동작합니다.

Panda/SPAS는 카니발 로그에서 확인한 ECAN 0x417(8바이트) 레버 입력도 지원합니다. 시작할 때 확인된 레버 규격 하나를 선택하고, 0x3C1과 0x417이 모두 있으면 0x3C1을 우선합니다. 선택된 신호의 체크섬·최신 수신·중립 상태를 확인하며, 램프 상태인 0x413을 레버 입력으로 대신 쓰지 않습니다. 적용 후 재시작이 필요하며 실제 점등은 차량에서 확인해야 합니다.

`CanfdBlinkerKickMode`는 ECU 응답 후 송신하는 0과 응답이 없을 때 순정 프레임 뒤에 송신하는 1을 선택합니다. 2와 3은 응답이 없을 때 순정 프레임을 기다리지 않고 25 Hz·100 Hz로 직접 송신합니다. 직접 송신이 들어간 Panda 펌웨어가 필요하고(없으면 1처럼 나가며 2는 25 Hz로 줄어듭니다) CAN 오류가 날 수 있으며, 직접 송신은 다음 OnRoad 시작부터 적용됩니다. 켜기는 다음 OnRoad 시작부터 적용되며 갱신된 Panda 펌웨어가 필요합니다. 끄기는 즉시 적용됩니다. Kick을 켜면 USB2CAN·BT2CAN 출력이 중단됩니다. 다음 OnRoad 시작 때 `CanfdBlinkerControl`이 꺼집니다.

`CanfdBlinkerSpas2Only`가 1·3·4이면 주차 ECU를 그대로 두고 묻지 않고 바로 SPAS2를 보냅니다. 그 밖에는 요청마다 주차 ECU에 묻고 0.4초 응답을 기다립니다. 답이 없으면 1번은 순정 프레임 뒤에 붙여 보내며, 앞선 무응답을 기억해 묻기를 건너뛰지 않습니다. 정지 요청을 거부(7F 28)하는 ECU도 0.4초를 다 기다린 뒤 SPAS2만 순정 프레임 뒤에 보냅니다. 0번은 항상 ECU 응답이 필요합니다.

기존 출력 설정값과 공통 자동 점등 설정값은 유지합니다. `AutoBlinkerControl=0`이면 자동 점등이 꺼져 있으므로 필요한 공통 기능을 선택하세요. D단에서 명시적인 블루투스 깜박이 버튼은 단발 요청으로 처리합니다. 이전 `CanfdBlinkerKickModelMode`의 독립적인 유지·3/5/7회 설정은 제거했습니다. SPAS 요청 종료 후 실제 램프의 잔여 점멸은 차량에 따라 달라집니다.

블루투스 깜박이 버튼의 유효한 단발 요청은 실제 같은 방향 램프가 켜지면 기존 차선변경 판단으로 전달합니다. 시속 30km 이상에서 조향 보조와 기존 차선·사각지대·조향 확인 조건을 만족해야 시작하며, 모델 관찰·수동 회전 자동 점등은 차선변경 요청으로 바꾸지 않습니다. 요청 종료나 리모컨 연결 끊김 뒤의 잔여 점멸은 새 차선변경을 시작하지 않습니다.

Panda/SPAS의 BT 단발 요청은 정상 입력에서 실제 램프의 켜짐·꺼짐 3회를 확인하고 종료합니다. 그 요청으로 시작한 같은 방향 차선변경은 시작부터 마무리까지 깜박이를 유지하며, 일찍 완료되어도 3회 점멸을 채웁니다. 레버 조작·입력 오류·연결 끊김이 우선하며, 진행 중 조향 보조 해제·취소·반대 조향에는 즉시 중단합니다. 램프 피드백이 없거나 고정되면 4초, 차선변경 상태가 끝나지 않으면 최대 15초로 제한합니다. 점등 연장이 새로운 차선변경 요청을 만들지는 않습니다.

수동 차로변경·수동 회전의 정상 완료가 빨라도 Panda/SPAS 출력은 첫 송신 요청부터 최소 2초 유지합니다. 송신 준비 중에는 관찰 시작부터 최대 2초 동안 정상 완료를 늦춥니다. 실제 레버 조작, 크루즈 취소, 기능 끄기, 반대 방향 램프, 입력·차선 오류는 즉시 종료 조건입니다. 실제 점멸 횟수는 차량에서 확인해야 합니다.

레버 신호가 있는 차의 Kick 램프는 격리하지 않습니다. 운전자 깜빡이처럼 읽히므로 약 1초만 켭니다. 레버 없는 차·순정 SPAS 없는 차 시험 기능은 자체 점등 기록과 램프 격리를 유지합니다.

**레버 신호 없는 차 허용(시험)** (`CanfdBlinkerKickNoLever`)은 `CanfdBlinkerKick`과 함께 켜는 시험 기능이며 기본 꺼짐입니다. ECAN에 순정 SPAS `0x165`(24바이트)·`0x16A`(32바이트)는 있지만 레버 `0x3C1`이 없는 카메라 SCC CAN-FD 차량(예: 투싼 HDA1)에서만 다음 OnRoad 시작부터 Kick을 켭니다. 레버 `0x3C1`이 있는 차량은 기존 조건 그대로입니다. 레버를 확인할 수 없으므로 자체 점등 기록과 램프 격리를 확인한 뒤에만 송신하고, 비상등이나 반대쪽 램프가 켜지면 즉시 멈춥니다. 같은 방향의 레버 조작은 구분하지 못합니다. Panda 펌웨어는 바뀌지 않습니다. P단에서 블루투스 깜박이 버튼으로 점등을 먼저 확인한 뒤 주행 시험을 하세요.

**순정 SPAS 없는 차 허용(시험)** (`CanfdBlinkerKickNoStock`)은 `CanfdBlinkerKick`과 함께 켜는 시험 기능이며 기본 꺼짐입니다. ECAN에 순정 SPAS `0x165`·`0x16A`가 아예 없는(주차보조 ECU 없는) 카메라 SCC CAN-FD 차량(예: 니로 하이브리드 2세대)에서 다음 OnRoad 시작부터 Kick을 켜며, 켜면 `CanfdBlinkerControl`은 꺼집니다. 순정 SPAS가 보이지 않는 동안에만 50Hz로 직접 보내고, 끝날 때마다 방향 0을 0.3초 보내 마무리합니다. 레버 신호 대신 자체 점등 기록과 램프 격리를 확인합니다. Panda 펌웨어는 바뀌지 않습니다.

**Panda/SPAS 깜박이 P단 시험** (`CanfdBlinkerKickTest`)은 Kick이 켜진 상태(재시동 후)에서 P단 정차, 크루즈 해제, 깜박이 꺼짐일 때 `1` 왼쪽 / `2` 오른쪽을 주행 때와 같은 경로로 3초 보내고 `0`으로 돌아갑니다. 레버가 있는 차는 레버가 중립이어야 합니다. 바깥 램프가 점멸하면 주행 중 자동 점등도 같은 경로로 동작합니다. `CanfdBlinkerKickMode`가 `0`이면 주차 ECU가 응답하지 않는 차에서는 아무것도 보내지 않으니 `1`로 두세요. 비상등이 켜지거나 P단을 벗어나면 바로 멈춥니다.

**일반 CAN 깜박이 출력(CGW1, 시험)** (`ClassicCgwBlinker`)은 일반 CAN 현대/기아 차량 전용 시험 기능이며 기본 꺼짐입니다. 켜고 다음 OnRoad를 시작하면, 버스 0에 8바이트 순정 CGW1(`0x541`)이 있고 페달 인터셉터를 쓰지 않는 일반 CAN 차량에서만 Panda가 이 출력을 허용합니다. CAN-FD 차량과 스위치를 켜지 않은 차량은 Panda 동작이 이전과 같습니다. 순정 CGW1 프레임에서 레버 방향과 해당 쪽 램프 비트만 바꿔 0.35초 간격으로 깜박이며, 순정 프레임 바로 뒤에 보냅니다. 자동 점등은 `AutoBlinkerControl` 등 공통 설정을 따릅니다(1: ATC 회전, 2: 회전과 내비 차로변경). 실제 레버나 비상등 조작은 즉시 출력을 멈추고, 끄기는 즉시 적용됩니다. 한 번의 요청은 최대 약 30초 동안 이어지며, 더 길면 1초 쉬었다가 계속합니다.

차량마다 결과가 다릅니다. 같은 방식으로 팰리세이드는 바깥 램프가 켜졌고, K5 DL3는 계기판과 후측방 표시만 켜졌습니다. 먼저 **일반 CAN 깜박이 P단 시험**(`ClassicCgwBlinkerTest`)을 쓰세요. P단 정차, 크루즈 해제, 순정 깜박이 꺼짐 상태에서 3초 보내고 0으로 돌아갑니다. 1 왼쪽 / 2 오른쪽은 CGW1만, 3 왼쪽 / 4 오른쪽은 CGW1과 `0x5B6`을 함께, 5 왼쪽 / 6 오른쪽은 `0x5B6`만 보냅니다. 3~6은 K5 DL3 바깥 램프 시험용이며 순정 `0x5B6`이 보이는 차량에서만 시작하고, Panda도 정차·크루즈 해제 상태에서만 허용합니다. 차 밖에서 바깥 램프가 점멸하는지 확인하고, 계기판만 켜지면 그 값으로는 지원되지 않습니다. 결과는 [깜빡이 제어 장치](indicator-adapters.md#classic-cgw1)의 표에 정리합니다.

`RadarTrackFlip`은 `0: 정상`(기본값), `1: 좌우 반전`입니다. 전방 레이더 트랙의 좌우 위치·횡속도를 함께 반전하여 선행차 선택과 표시에 적용하며 SCC·코너·비전은 그대로 유지합니다. 차종별 자동 반전은 없고, 실제 좌우 불일치가 확인된 차량에서만 사용합니다. 변경 후 재시동 또는 재부팅하면 다음 OnRoad 시작부터 적용됩니다. [레이더 좌우 반전](radar.md#radar-track-flip)을 참고하세요.

Bosch MRRevo14F 수신을 지원하는 버전에서 Bosch MRRevo14F 후보 차종(실차 검증은 아반떼 AD뿐)의 Bosch 메시지 그룹이 감지되고 `EnableRadarTracks=1`~`3`이면, 이미 전송 중인 트랙을 passive 방식으로 수신하며 시작 시 레이더 활성화 UDS 쓰기와 SCC ECU 통신 비활성화를 건너뜁니다. `EnableRadarTracksResult`는 갱신하지 않으므로 실제 수신·CAN 유효성·레이더 오류로 확인하세요. 별도 방향지시등 ECU 통신 비활성화 요청과 주기적인 tester-present 진단 유지 메시지는 기존의 개별 조건에 따라 계속 동작합니다. passive는 차량 제어 전체가 꺼진다는 뜻이 아닙니다. [Bosch passive 수신 예외](radar.md#bosch-passive-reception)를 참고하세요.

`EnableRadarTracks=1`~`3`에서는 확인된 프런트 선행차의 바깥쪽 레이더 움직임과 비전의 먼 차량 전환이 일치하면 ACC의 미래 추종 거리 요구를 제한적으로 완화합니다. [CUT-OUT 예측 처리](radar.md)를 참고하세요.
- `CarrotRadarMode`: 전방·코너 레이더로 차량의 움직임을 계속 추적해 끼어드는 차량을 감지하고, 카메라 영상과 레이더 정보를 새로운 방식으로 맞춰 앞차를 선택합니다. 코너 레이더와 레이더 트랙 기능이 모두 없는 차량에서는 기존 방식과 동일하게 동작합니다. 가감속 동작이 달라질 수 있으므로 검증을 마친 동일 차량에서만 켭니다. 변경값은 다음 OnRoad가 시작될 때 고정되므로, 변경 후 현재 주행을 끝내고 차량을 재시동하거나 기기를 재부팅해야 적용됩니다. 기존 `RadarMotionMode` 값은 업데이트 후 처음 시작할 때 새 이름으로 한 번 자동 이관됩니다.
- `CarrotRadarCutInSensitivity`: 당근레이더모드 전용 CUT-IN 감도입니다. `0`은 사용 안 함, `1`은 둔감, `3`은 보통(기본값), `5`는 아주 민감이며 `2`와 `4`는 중간 단계입니다. 단계 `1`~`5`는 실제 측정 움직임이 각각 `0.50`, `0.40`, `0.35`, `0.25`, `0.20초` 계속될 때 확정하며, 물리 미래 예측시간은 5.0초로 고정합니다. 전방 레이더의 최근 실측 이력에서 0.50m 이상 강한 단방향 진입이 확인되면 timestamp 양자화로 확정을 놓치지 않도록 최대 20Hz 레이더 한 프레임만 반영하며, 작은 인접 차로 흔들림에는 적용하지 않습니다. 기존 레이더모드와 `EnableCornerRadar`에는 영향을 주지 않습니다. 다음 OnRoad 시작 때 읽으므로 변경 후 차량을 재시동하거나 기기를 재부팅해야 적용됩니다.
`DriverMonitoringEnabled`의 기본값은 켜짐이며 Carrot Web 설정 검색에서만 찾을 수 있습니다. 파라미터 이름으로 검색하세요. 끄기 기능은 DM 카메라가 없거나 고장 난 경우를 위한 것으로, 기본 켜짐을 변경하지 않는 것을 권장합니다. 끄면 일반 주행 중 운전자 감시 경고·감시로 인한 강제 감속·재사용 제한이 사라지며, 사용 지역과 조건에 따라 적용 법규나 운행 요건에 위배될 수 있습니다. Driver View에서는 얼굴 미리보기만 유지하고 판정은 중립입니다. Web에서 끈 설정은 다음 주행과 재시작 후에도 유지되므로 직접 다시 켜야 합니다. 파일·QR 백업, 복원 및 설정 프로필은 이 값을 제외합니다. 복원 작업은 현재 값을 바꾸지 않으며 다른 기기의 끄기 값을 가져오지 않습니다.

기어와 속도에 관계없이 정차 중에도 실제 차량 CANCEL 버튼을 현대·기아·제네시스는 0.5초, 그 외 브랜드는 3초 안에 세 번 누르면 `DriverMonitoringEnabled` 설정을 바꾸지 않고 현재 시동 구간 동안 감시를 끕니다. 기어 또는 속도가 바뀌어도 횟수를 초기화하지 않습니다. 자동 제어 CANCEL 반사와 BT CANCEL은 세지 않습니다. 다른 차량 버튼의 누름 또는 놓음 신호, 무효·오래된 차량 상태, 입력 스트림 끊김이나 시간 초과는 횟수를 초기화하며, 실제 입력과 구분할 수 없는 순정 ACC 속도 버튼 반사도 보수적으로 초기화할 수 있습니다. 다음 시동을 켜거나 manager/기기를 재시작하면 임시 꺼짐 상태만 해제하므로, 저장된 설정이 켜짐일 때만 감시가 다시 켜집니다. `DriverMonitoringMode`와 `CarrotVisionEnabled`는 바꾸지 않습니다.

- `DriverMonitoringMode`: 운전자 감시가 켜져 있을 때 적용됩니다. 2·3은 관공서·경찰 등 업무용 PDA 사용 환경 시험 전용으로, 실험 모드에 더해 2는 휴대폰 사용 판정을, 3은 휴대폰 사용과 고개 방향 판정을 끕니다(눈 감김·졸음 감시는 유지). 일반 사용자는 쓰지 말고 통제된 공도 시험 환경에서만 사용하세요. 기본값 0은 카메라 사용 시 콤마 순정 감시 기준이며, 카메라 미장착·고장 시에는 15·30·45초 조작 감시로 전환합니다. 1은 빈 도로 시간 완화와 조작 후 카메라 경고 유예를 적용하는 시험 전용 실험 모드입니다. 공통 예외로 P단·완전 정차·인게이지 해제가 유효한 신호로 1초간 확인되면 재사용 제한을 초기화합니다. 모드 변경은 재부팅 없이 약 0.5초 주기로 적용됩니다. 전환해도 누적 감시시간·경고 횟수·재사용 제한은 초기화되지 않으며, 이전 조작 유예와 전방주시 연속 판정은 종료됩니다. [운전자 감시와 실험 모드 조건](driver-monitoring.md)을 확인하세요. 현대·기아·제네시스 CAN-FD의 검증된 원본 `STEER_TOUCH_2AF` 수신 신호를 차종명 제한 없이 처리하며 카메라·모드에 따라 유지와 새 접촉을 구분합니다.
- `CarrotVisionEnabled`: 운전자 감시와 별도로 웹 도로 영상을 켭니다. `DisableDM`은 이관 전용이며, 기존 `DisableDM=2`의 영상 기능만 최초 전환 시 `CarrotVisionEnabled`로 승계합니다.
- `SpeedFromPCM`: 기본값은 `2`(커브·카메라 감속)이며, PCM 차량의 버튼 스패밍과 속도 선택에 영향을 줍니다. `3`에서 토요타·렉서스는 순정 설정속도를 사용하며 가감속 제어 방식은 바뀌지 않습니다. `TOYOTA_RAV4_TSS2_2022`의 PCM 직접 가감속에서는 `0`도 유효한 순정 설정속도 변경·크루즈 재개를 반영하며 낮은 감속 목표를 유지합니다. [버튼 전송 상세](buttons-presets.md#button-spam)를 참고하세요. 순정 크루즈를 쓰는 현대·기아·마쓰다에서 이 값을 `0`이나 `3`으로 두면 순정 설정속도가 openpilot이 계산한 속도를 따라가므로, 차간·가속·정지 설정이 메뉴에 나옵니다(웹 페이지를 새로 열면 보임). `3`은 정지 상황에서만 계산한 속도를 씁니다. `StopGoLongAssist`와 강도 두 개, `AChangeCostStarting`은 `SpeedFromPCM` 값과 상관없이 자동 재출발을 누르는 시점에 걸리므로, 순정 크루즈를 쓰는 차에는 늘 메뉴에 나옵니다.

- `CommaPedalEnabled`: 기본값은 꺼짐입니다. `CC_ONLY_CAR` 플래그가 있는 ACC 미장착 차량에서 명시적인 차량별 페달 설정, 장치 CAN 수신 조건, 기존 제어·안전 조건을 만족할 때 Comma Pedal 종방향 경로를 허용합니다. 차량의 **Cruise ready가 꺼져 있을 때에만** 작동하며, Cruise ready 상태에서는 순정 크루즈 컨트롤이 우선하여 Comma Pedal 제어를 사용할 수 없습니다. 공통 프로토콜을 재사용할 수 있으며, 현재 제공되는 DBC·튜닝·safety profile은 Kia Ray EV용입니다. 다른 차량에는 해당 차량의 설정이 필요하고 Ray 값을 자동 적용하지 않습니다.

저장한 값은 **다음 차량 파라미터 초기화**부터 적용되며, 실행 중인 제어 경로는 즉시 바뀌지 않습니다. CarrotPilot에서의 Comma Pedal 실차 정상 작동은 아직 확인되지 않았습니다. 장치 펌웨어·전압 보정은 변경하지 않으며, 작동 단계별 확인 항목은 [Comma Pedal 점검 가이드](../../comma_pedal.md)를 참고하세요.

`HardwareC3xLite`는 일반 C3/C3X에서는 반드시 꺼 두고 C3X Lite에서만 켠 뒤 기기를 재부팅하세요. 이 설정을 켜면 존재하지 않는 앰프를 초기화하지 않아 I2C 재시도로 인한 시작 지연을 없애고, 경고음을 GPIO 부저로 출력합니다. 또한 `micd`, `soundd`, `loggerd`를 실행하지 않고 `RecordAudio`를 끄므로 이 하드웨어 모드에서는 일반 주행 로그 기록을 사용할 수 없습니다.

<a id="display"></a>
## 화면 표시

화면 표시에는 34개 항목이 있습니다. 외부 HUD 항목은 별도 하드웨어의 화면 구성과 출력 방식을 조정합니다.

`ClusterHud`(외부 HUD 활성화)는 **본체 USB에 직접 연결한 HUD**를 켜고 끄는 설정입니다. Jetson에 연결한 HUD는 이 값이 `0`이어도 자동 실행되며, 기본적으로 시동 OFF 시 화면을 끕니다. 시동 OFF에도 표시하려면 기존 `ClusterHudDebug`의 항상 켜기를 사용합니다. 밝기·화면 구성 설정은 Jetson HUD에도 적용됩니다.

ESP32-S3 Wi-Fi 디스플레이 지원은 제거되었습니다. USB 디스플레이를 Jetson에 연결하세요. 지원 수신기는 추론 중 제한된 USB 전송으로 HUD·지도·신호등 정보를 받으며, 구형 수신기는 업데이트 전까지 Wi-Fi를 사용합니다. Git Pull로 업데이트하고 Jetson 런타임이 바뀌면 양쪽 장치를 재부팅합니다.


Jetson HUD에는 `jetSON` 아래에 Jetson 내부 센서의 최고 온도가 표시됩니다. 전체 내비게이션·그래프 화면에서는 우측 상단에 표시하며, 온도 정보가 3초 이상 갱신되지 않으면 `--°C`로 바뀝니다. 각 센서의 장치 설정 온도 한계보다 5°C 낮은 지점부터 상단에 온도 높음 경고, 한계 도달 시 과열 경고를 표시합니다. 예를 들어 성능 제한 온도가 99°C인 장치는 94°C부터 사전 경고합니다. 경고가 나타나면 팬과 통풍 상태를 확인하세요. 차량 운전 경고가 우선 표시되며, 이 온도 표시는 본체 온도·메모리 통계와 구분됩니다. 이 기능은 업데이트된 Jetson HUD 소프트웨어가 필요합니다.

`CarrotVisionEnabled`를 켜면 외부 HUD와 웹 카메라뷰를 함께 사용할 수 있습니다. 동시 영상 사용 시 기기 부하가 증가할 수 있습니다. 사용 방법은 [웹당근 안내](carrot-web.md)를 참고하세요.

| 중분류 | 파라미터 | 용도 |
|---|---|---|
| 정보 표시 | `ShowDebugUI`, `ShowTpms`, `ShowDateTime`, `ShowDeviceState`, `ShowLaneInfo`, `ShowRadarInfo`, `ShowPlotMode`, `ShowNavMap` | 주행 화면의 디버그, 타이어, 시간, 차선, 레이더와 경로 정보, 지도 |
| 경로 표시 | `ShowPathMode`, `ShowPathColor`, `ShowPathColorCruiseOff`, `ShowPathModeLane`, `ShowPathColorLane` | 레인리스·레인모드·크루즈 OFF 상태의 경로 모양과 색상 |
| 밝기·주행화면 | `ShowCustomBrightness`, `CarrotUiRenderer`, `ShowModelView` | 주행 중 밝기, 주행 화면 선택과 카메라·모델 표시 조합 |
| 외부 HUD·기본 | `ClusterHud`, `ClusterHudBrightness`, `ClusterHudOrientation`, `ClusterHudMirror`, `ClusterHudTheme`, `ClusterNaviMapTheme`, `ClusterNaviMapType`, `ClusterNaviMapFps`, `ShowCameraWithCluster` | TURZX 외부 HUD, 밝기, 화면 회전, 미러링과 지도 테마 |
| 외부 HUD·화면·카메라 | `ClusterHudEncoder`, `ClusterHudScreenMode`, `ClusterHudPanelLayout`, `ClusterHudCameraViewMode` | 인코더와 화면·카메라·좌우 패널 구성 |
| 외부 HUD·레이더 표시 | `ClusterHudRadarInfo`, `ClusterHudRadarDisplay`, `ClusterHudRadarSourceColor` | 외부 HUD의 레이더 정보와 색상 |
| 외부 HUD·디버그 | `ClusterHudDebug` | 진단 정보 |

ARS 표시 스트림을 지원하는 RAV4 2022에서는 장치 기본 주행 화면의 `ShowRadarInfo=3`이
제어용 앞차 목록과 분리한 옆 차선 객체도 표시합니다. 1/2와 다른 수신기의 동작은 유지합니다.
표시가 제동 대상 선택이나 Toyota 코너레이더 지원을 뜻하지는 않습니다. [표시 조건](radar.md)을 참고하세요.

USB 외부 HUD 출력은 **10 FPS**로 고정되며, eGPU가 활성화되면 렌더링·인코딩·USB 출력 모두 **5 FPS**로 전환됩니다. eGPU 활성 상태가 바뀌면 자동 반영되며, H.264 인코더의 FPS 변경에는 HUD 재시작이 동반됩니다. Android 지도 입력의 `ClusterNaviMapFps`는 별도 설정입니다.

Onroad에서는 본체 UI가 CPU 6번, 외부 HUD가 CPU 7번을 일반 스케줄링의 낮은 우선순위(nice 19)로 사용합니다. Offroad에서는 4~7번 코어 절전에 대응해 0~3번으로 복귀하며, 항상 켜짐 디버그 출력도 같은 복귀 규칙을 따릅니다. FPS·CPU 코어 선택과 실시간 우선순위 설정은 제거되어 이전 저장값은 적용되지 않습니다. 부하가 높으면 실제 갱신율은 출력 제한보다 낮아질 수 있습니다.

`ShowNavMap`은 주행 화면 오른쪽에 Mapbox 지도를 진행 방향 위로 표시합니다. `0` 끄기, `1` 미니맵(야간 내비 지도), `2` 위성지도이며, 경로가 있으면 파란 선으로 겹쳐 그립니다. Mapbox Public 키가 필요합니다. 타일은 mapsd가 받아 기기에 30일(최대 256MB) 저장하고, 화면은 새 타일이 들어올 때만 디코드해 GPU로 회전·이동합니다.

`ShowPlotMode`는 주행 중 진단 그래프를 선택하며 `0`은 표시를 끕니다. `4`와 `5`는 모두 주 제어 대상 앞차(`radarState.leadOne`)를 사용하며, mici 본체에서도 앞차 메시지의 값이 바뀌면 그래프에 반영합니다.

| 색상 | `4`: 앞차 가속도·상대속도 | `5`: 앞차 가속도·저크 |
|---|---|---|
| 노랑 | 내 차의 계획 가속도 첫 값 `longitudinalPlan.accels[0]` (m/s²) | 내 차의 실제 가속도 `carState.aEgo` (m/s²) |
| 초록 | 앞차의 추정 가속도 `leadOne.aLeadK` (m/s²) | 앞차 가속도 `leadOne.aLead` (m/s²) |
| 주황 | 앞차와의 상대속도 `leadOne.vRel` (m/s) | 앞차 가속도 변화율 `leadOne.jLead` (m/s³) |

상대속도는 음수일 때 앞차와 가까워지고 양수일 때 멀어집니다. 앞차가 검출되지 않으면 앞차 값은 0으로 표시되며, 이 설정은 진단 표시만 바꾸고 차량 제어에는 영향을 주지 않습니다.

**온로드 그래픽**(`CarrotUiRenderer`)의 기본값은 레거시(`0`)입니다. `1`(모던)을 고르고 재부팅하면 콤마 3·3X의 주행 화면이 새 그림으로 바뀝니다. 속도, 앞차 거리, 차선, 회전 안내와 경고 표시의 배치가 다르고 홈과 설정은 그대로입니다. 설치된 버전에 모던 화면 실행 파일이 없거나 모던 화면이 실패하면 기존 화면이 나옵니다. 지도 화면(`ShowNavMap`)을 켠 동안에도 기존 화면입니다. **콤마 4 화면에는 영향이 없어 콤마 4의 메뉴에는 나오지 않습니다.**

**당근웹 선택**(`CarrotWebMode`)의 기본값은 지금 당근웹(`0`)입니다. `1`을 고르고 재부팅하면 새 당근웹이 열립니다. [접속과 복구 방법](carrot-web.md#web-version)을 확인하세요.

`ShowCustomBrightness=0`은 주변 밝기에 따른 자동 조절입니다. `ShowCameraWithCluster=0`은 외부 HUD 연결 중 본체 카메라를 숨기는 기존 기본 동작이고, `1`은 본체 카메라 영상을 표시합니다. `ClusterHud` 계열은 지원되는 외부 HUD를 연결한 경우에만 사용하세요.

**C4 주행 화면을 빠르게 세 번 두드리면 북마크가 저장됩니다.** 두드리는 사이가 0.3초를 넘지 않아야 합니다. `북마크 저장됨`이 잠깐 나오고, 더 급한 알림이 떠 있으면 그 알림이 대신 보입니다. 그 순간의 로그 조각과 바로 앞 조각 두 개는 저장공간이 모자랄 때 나중에 지워집니다(최근 북마크 5개까지). 한 번 두드리면 전처럼 바로 홈으로 갑니다. 빠르게 두 번 두드려도 홈이고, 홈에서 설정을 열려면 0.3초 뒤에 다시 누르세요.

**C4 주행 화면은 모두에게 같습니다.** 주변 차의 레이더 속도, 운전자 눈 표시(크루즈를 켜지 않아도), 상단 정보(CPU·SR·Route)는 항상 나오고 시계는 나오지 않으며, 카메라와 차선·경로를 함께 그립니다. 그래서 `ShowRadarInfo`, `DmPreviewAlways`, `ShowDebugUI`, `ShowDateTime`, `ShowModelView`는 지금 당근웹의 C4 설정 메뉴에 없습니다. C4 화면과 지금 당근웹이 쓰지 않는 `ShowTpms`, `ShowDeviceState`, `CarrotTireTrajectory`, `ShowNavMap`도 없습니다. 전에 저장한 값은 지우지 않지만 C4 화면은 따르지 않습니다. C4의 지금 당근웹 주행 화면은 레이더 정보를 `3`으로 그리고, 외부 HUD의 시계는 기본값대로 항상 나옵니다. 새 당근웹(`CarrotWebMode=1`)은 자기 메뉴와 저장된 값을 자기 주행 화면에 그대로 씁니다. C3/C3X는 전과 같습니다. 외부 HUD 연결 중 `ShowCameraWithCluster=0`이면 본체의 카메라와 차선·경로를 모두 숨깁니다.

`ClusterHudBrightness=0`은 카메라 노출값을 따르는 자동 밝기이고, `1~100`은 고정 밝기입니다. `ClusterHudOrientation`은 `0`(0도)과 `2`(180도)만 지원하며 `1`, `3`은 무시합니다. 실행 중인 TURZX 프로세스는 두 저장값을 100ms마다 확인합니다. 밝기는 실행 중 적용되고, 관리형 H.264의 회전값이 바뀌면 HUD가 자동 재시작되어 캡처와 동일한 스트림 설정 절차로 적용됩니다.

`ClusterHudPanelLayout=0`은 `ClusterHudCameraViewMode`가 선택한 주행 화면을 왼쪽에, 화면 모드·디버그·내비 상태에 따라 선택되는 정보 패널을 오른쪽에 배치합니다. `1`은 두 영역을 서로 바꿔 정보 패널을 왼쪽에, 주행 화면을 오른쪽에 표시합니다. 실행 중 약 1초 안에 적용되며 재시작하지 않습니다. 전체화면 그래프와 전체화면 내비처럼 좌우 영역이 없는 모드는 바뀌지 않습니다. `ClusterHudDebug`은 HUD 상시 출력과 디버그 UI·내비 입력을 강제로 켜는 설정이며, 그 결과 표시되는 디버그·내비 정보 패널도 선택한 좌우 배치를 따릅니다.

외부 HUD가 USB로 연결된 동안 `ShowCameraWithCluster=0`이면 일반 C3/C3X와 mici의 본체 주행 화면은 검은 배경으로 전환하고 카메라 영상과 모델 경로 렌더링을 생략합니다. `1`이면 이 연결 전용 억제를 해제해 본체 카메라 영상과 기존 주행화면 렌더 경로를 사용합니다. 값은 주행 중에도 최대 약 5초 안에 반영됩니다. 어느 값에서도 속도·제한속도·운전자 상태·경고·주행 상태 테두리 등 본체 HUD는 계속 표시되며, 외부 HUD 연결이 끊기면 이 옵션은 화면에 영향을 주지 않습니다. `0`에서도 `camerad`와 모델 입력은 계속 동작하고 본체 화면의 중복 렌더링만 줄입니다.

`ClusterHudScreenMode`의 최종 화면 구성은 다음과 같습니다.

- `-1`은 카메라 뷰 `0`, `1`의 3D 화면에서만 정보 패널과 월드 이동을 제거하고 전체 폭을 사용합니다. 왼쪽 HUD는 기존 여백을 유지하고, 오른쪽 게이지·TPMS는 물리 화면 오른쪽 여백에 맞추며, 시계·월드·방향지시등은 전체 화면 중앙축을 사용합니다. 로드카메라 뷰 `2`에서는 내비 유무에 따른 자동 주행 리포트와 `ClusterHudPanelLayout`까지 `0`과 완전히 동일하게 동작합니다.
- `0`은 기본 화면입니다. 내비가 수신되면 내비 패널을, 수신되지 않으면 주행 리포트를 자동으로 표시합니다.
- `1`은 라이브 지연·토크·조향·횡방향 계획을 2×2 카드로 묶은 일반 디버그 화면입니다. 3D 카메라 뷰에서는 모드 `0`처럼 1124px 주행 영역에 월드와 주행 HUD를 맞추고, 반대편 792px 정보 영역 전체를 네 개의 라이브 디버그 카드가 사용합니다. 가속·조향·연료·요소수 게이지와 TPMS는 주행 영역의 오른쪽 경계 안에 유지됩니다.
- `2`는 고정 시스템 디버그 화면입니다. 상세 카드에는 네트워크·출력 해상도/프레임률·카메라 상태·메모리 용량·코어별 CPU 사용률을 표시하고, 시스템 헬스 카드에는 CPU·온도·메모리·디스크 사용량을 2×2 원형 게이지로 표시하며 디바이스 피치/요 타깃과 각도 숫자도 함께 보여 줍니다. 3D 카메라 뷰에서는 모드 `0`처럼 1124px 주행 영역에 월드와 주행 HUD를 맞추고 두 카드는 반대편 792px 정보 영역을 사용합니다. 내비 연결·라이브 안내·내비 디버그 상태와 관계없이 이 화면을 유지하며, 내비·`NAVI DISCONNECTED`·경로 오버레이·주행 리포트로 자동 전환하지 않습니다.
- `3`은 주행 장면을 끄고 `ShowPlotMode` 그래프를 크게 표시합니다.
- `4`는 3D 월드와 주행 HUD를 모드 `0`과 같은 1124px 주행 영역에 맞추고, 반대편 792px 정보 영역 전체에 같은 그래프를 표시합니다. 가속·조향·연료·요소수 게이지와 TPMS는 주행 영역의 오른쪽 경계 안에 유지되며, 좌우 패널을 바꾸면 그래프와 주행 영역이 서로 함께 교환됩니다.
- `5`는 주행 리포트를 항상 표시합니다.
- `6`은 외부 내비를 전체화면으로 표시합니다.
- `7`은 왼쪽 주행 화면과 오른쪽 Nav 모델 흑백 지도를 함께 표시합니다. 카메라/3D 주행 화면, 속도·조향 정보와 경고를 유지하며 공유 렌더링 이미지를 사용합니다. 경로·GPS·지도 데이터가 없으면 검은 화면 또는 대기 문구를 표시합니다. 지도 표시는 최대 초당 2회 갱신하며, 이 설정은 주행 모델 선택을 바꾸지 않습니다.

`ClusterHudScreenMode=5`는 정보 패널에 실시간 주행 리포트를 표시합니다. 기본 화면 모드(`0`)에서도 실시간 내비가 수신되지 않는 동안에는 이 리포트가 자동으로 표시되고, 수신이 시작되면 내비 패널로 돌아갑니다. 리포트 배경·카드·테두리·기본/보조 글자와 값이 없는 상태의 색상은 현재 `ClusterHudTheme`를 따라 자동·다크·라이트 모드에 맞게 전환됩니다. 넓은 카드에는 주행 시간·거리·평균/최고 속도·자동주행 비율·최대 가감속·급가감속/급코너 횟수를 큰 글씨로 표시합니다. 작은 카드는 CPU·온도·메모리·디스크 사용량을 2×2 원형 게이지로 표시하고, 하단 타깃은 저장된 디바이스 피치(P)와 요(Y)를 정상 중심점 대비 상하·좌우 방향으로 시각화하면서 각도 숫자도 함께 표시합니다. 주행 화면 아래에는 브랜치·네트워크 주소·프레임률 상태를 계속 표시하고, 리포트와 겹치는 코어 사용량 문구만 생략합니다. 로드카메라 화면에서는 감지 차량을 내부가 투명한 라운드 사각 프레임으로 감싸고 기존 감지 색상을 테두리에 적용합니다. 그룹화되지 않은 레이더 감지점은 같은 방식의 작은 소스 색상 표식으로 표시합니다. 차량 프레임은 가벼운 단일 테두리로 그리고, 화면 경계에서 일부만 투영되거나 레이더 방위값 때문에 비정상적으로 길어지는 프레임은 표시하지 않습니다.

외부 HUD는 기기의 `LanguageSetting`을 따라 주행 리포트, 주행 모드와 내비 상태 문구를 한글(`ko`) 또는 영어(`en`)로 실시간 전환합니다. 중국어를 포함한 그 밖의 언어값은 영문으로 표시합니다. `IsMetric`이 켜져 있으면 현재/설정/제한 속도, 내비, 레이더 라벨과 주행 리포트를 `km/h`, `m`, `km`로 표시하고, 꺼져 있으면 `mph`, `ft`, `mi`로 변환합니다. 가속도와 온도는 각각 `m/s²`, `°C`를 유지합니다. 두 설정은 약 1초마다 확인하므로 HUD를 다시 시작하지 않아도 적용됩니다.

기본 화면과 로드카메라 화면의 TPMS는 같은 위치에 표시됩니다. 기존 압력 글자 크기는 유지하며, 네 압력값을 단순한 장난감 자동차의 큰 바퀴 안에 각각 배치합니다. 네 값이 모두 없을 때만 전체가 숨겨지고, 일부 값만 없으면 해당 바퀴에 `--`를 표시하며 31 psi 미만은 빨간색으로 표시합니다.

속도 표시 옆의 주행 모드 문구는 배경과 테두리 없이 속도 숫자의 마지막 자리 위에 확대 표시합니다. 연비는 녹색, 안전은 주황색, 일반은 흰색, 고속은 빨간색입니다. 기어 배지도 내부 배경 없이 글자와 테두리만 표시합니다. 왼쪽 위의 조향/LFA·Wi-Fi·시계는 화면 가장자리 및 아이콘 사이 여백을 넓히고, 제한속도 표지는 약간 왼쪽으로 배치합니다.

`ClusterHudTheme=1`(다크)은 일반 HUD의 빈 배경을 지도와 `NAVI DISCONNECTED` 상태 영역에 사용하는 것과 같은 순수 검정으로 표시합니다. 자동(`0`)도 18:00~06:00에는 같은 다크 팔레트를 사용합니다. 도로, 게이지와 일반 정보 패널은 구분과 가독성을 위해 서로 다른 어두운 음영을 유지합니다.

CAN FD 현대·기아 하이브리드 차량에서 외부 HUD의 초록색 `EV` 표시는 ECAN에 `0xFA`와 `0x230`이 모두 DLC32로 존재할 때만 활성화됩니다. `0x230`의 4비트 하이브리드 동력 흐름 모드를 해석해 확인된 모터 주행·회생 모드 1, 2, 6에서 `EV`를 표시합니다. 일반 HUD에서만 현재 속도와 설정 속도 사이에 표시하며, 전체 내비 화면에서는 표시하지 않습니다. 그 밖의 모드이거나 지원 조건 또는 샘플이 없거나, 유효하지 않거나, 오래된 경우에도 표시하지 않습니다.

일반 외부 HUD는 현재 속도 위의 교통 상태 점 옆에 현재 주행 모드도 표시합니다. `MyDrivingMode` 값에 따라 `1` 연비는 초록색, `2` 안전은 주황색, `3` 일반은 흰색, `4` 고속은 빨간색 배지로 표시합니다. `longitudinalPlan`이 없거나 유효하지 않거나 오래되었거나 모드 값이 범위를 벗어나면 배지를 숨기며, 전체 내비 화면에서는 표시하지 않습니다. 당근크루즈가 켜져 있으면 배지 대신 초록색 `Carrot`을 표시하고, 자동 구간을 기다리는 동안에는 회색으로 표시합니다. 이 글자는 `longitudinalPlan`이 없어도 나옵니다. 바로 왼쪽의 빨강·초록 점은 주행 모드가 아니라 모델의 교통 상태를 나타내는 별도 표시입니다.

일반 화면과 도로 카메라 화면의 TPMS는 가속·조향·연료·요소수 게이지 아래에서 같은 고정형 차량 그림과 위치를 사용합니다. 네 압력값이 모두 없을 때만 전체 표시를 숨기며, 일부 값만 없으면 해당 위치에 `--`를 표시합니다. 31 psi 미만은 빨간색이고 차량 그림 바깥에는 별도 배경이나 외곽선을 그리지 않습니다. 외부 내비가 활성화됐거나 내비 대시보드가 연결되면 기존 우측 하단 `NAVI` 대신 Wi-Fi 아이콘 아래에 초록색 `NAV`를 표시합니다. 중앙 시계와 EV·연료·요소수 표시는 그대로 유지됩니다.

### Carrot Vision AR과 리플레이 내비 이벤트

Carrot Vision에는 `carrot_settings.json` 카탈로그와 별도로 **AR 표시**와 **AR 디버그** 설정이 있습니다. **AR 표시**를 켜면 Vision 영상 위에 주행 안내를 표시하며, 켜져 있는 동안에만 추가 실시간 데이터를 요청합니다. **AR 디버그**는 표지·앵커·렌더 수, 현재 차단 사유와 복사 가능한 변화 이력을 진단 패널에 표시합니다.

리플레이 이벤트 타임라인은 당근내비 연결과 경로 세션 변경, 현재·다음 주행 안내, 권장 차선, 도로 안전 안내, 구간단속, 신호와 교차로 안내의 변화를 구분해 표시합니다. 이 항목들은 리플레이에 기록된 상태 변화를 검토하기 위한 이벤트 라벨입니다.

<a id="system"></a>
## 시스템

시스템에는 녹화, 전원, 네트워크, 지도, 소리와 소프트웨어 메뉴를 다루는 8개 항목이 있습니다.

| 중분류 | 파라미터 | 용도 |
|---|---|---|
| 녹화·전원 | `RecordRoadCam`, `MaxTimeOffroadMin` | 도로 카메라 저장과 시동 OFF 후 자동 전원 종료 시간 |
| 네트워크·지도 | `CarrotWebMode` | 당근웹 버전. 지금 당근웹에서는 맵박스 키도 여기서 넣음 |
| 사운드 | `SoundLanguageSetting`, `SoundVolumeAdjust`, `SoundVolumeAdjustEngage` | 안내음 언어와 일반·인게이지 볼륨 |
| 소프트웨어 | `SoftwareMenu` | Carrot Web의 소프트웨어 메뉴 활성화 |

- `RecordRoadCam`: `0` 녹화 안 함, `1` 일반 카메라, `2` 일반+광각 카메라입니다. 저장 공간 사용량을 확인하세요.
- `MaxTimeOffroadMin`: 시동이 꺼진 뒤 장치가 자동으로 꺼질 때까지의 시간입니다.
- `SoftwareMenu`: 메모리 문제가 있을 때 끌 수 있는 Carrot Web 메뉴 설정입니다.

`SoundVolumeAdjust`는 일반 안내음의 음량을 조절합니다. DM 첫 경고음은 출력 음량 최소 70%, 마지막 경고음은 항상 100%이며 볼륨 설정이나 주변 소음에 의해 낮아지지 않습니다. 그보다 앞선 화면 예고는 무음입니다. 자세한 내용은 [운전자 모니터링](driver-monitoring.md)을 참고하세요.

실험 DM은 주변 이동 차량이 없다가 처음 나타날 때만 20초간 기본 감시로 전환하고, 차량 추가로 시간을 연장하지 않습니다. 이후 실험 감시로 복귀하되 차량이 남아 있으면 빈 도로 추가 완화는 적용하지 않습니다.

<a id="always-on-changes"></a>
## 항상 적용되는 변경 (설정 없음)

아래 수정은 설정 없이 적용됩니다.

CCNC 계기판(`CcncClusterDisplay`에 적은 차량):

- HDP 차간: HDP가 켜져 있으면 실제 차간 단계를 표시합니다(이전에는 항상 4). 1~3단계는 HDP 간격 스타일로 그리고, 차간을 바꾸면 순정 「차간거리 N」 팝업을 2초 띄웁니다.
- 측면 물체: 순정 프레임이 거리 0으로 보낸 측면 박스를 회색 차로 그립니다.
- 정차 중 아이콘: 조향이 켜진 인게이지 상태면 조향이 쉬는 정차 중에도 조향·차로변경 아이콘을 유지합니다.
- 순정형 표시: 모델과 카메라가 모두 못 보는 차선은 그리지 않고, 카메라가 점선으로 본 차선은 점선으로 그립니다(아이오닉5 PE·그랜저 GN7·EV4). 조향 상태에 따라 차로 색을 바꾸고, 앞차 링을 오픈파일럿 목표 차간 거리에 두며(크루즈가 아닐 때는 흰 링), 크루즈를 켜거나 끌 때 순정 팝업을 2초 띄우고, 오픈파일럿 경고 일부를 순정 문구로 띄웁니다. 크루즈 또는 조향 중에는 HDP 아이콘을 켭니다(아이오닉5 PE·그랜저 GN7·EV4).
- 신호등 배경: 오픈파일럿이 빨간불을 감지하는 동안 빨간 배경, 초록불로 바뀐 뒤 2초만 초록 배경입니다.
- 차로변경 보류: 회전교차로 표지 뒤 차로변경을 보류하는 동안 배경이 빨갛게 점멸합니다. 차로변경 금지 터널에서 조향 중 깜빡이를 켜면 터널 작동 불가 문구를 띄웁니다(아이오닉5 PE·그랜저 GN7·EV4).

현대·기아 CAN-FD 카메라 SCC + 오픈파일럿 롱컨:

- 설정속도·차간 동기화: 인게이지 중 순정 SCC가 일반 크루즈 상태이고 약 11km/h 이상이면, 카메라 버스에 +/−/GAP을 짧게 눌러 카메라의 설정속도·차간을 오픈파일럿과 같게 맞춥니다. 기기가 끊겨도 차는 같은 속도·차간으로 이어 갑니다. 0x10B `CRUISE_BUTTONS_ALT2` 차량은 제외하며, 운전자 버튼 입력 뒤 1초를 기다립니다.
- 재시작 인계: 기기가 (재)시작될 때 순정 SCC가 크루즈 중이면 그대로 주행하고, 오픈파일럿이 순정 설정속도로 인게이지합니다. 시작 후 30초 안에만 확인하며, 취소·MAIN 입력이 있으면 끝냅니다.
- 패들 정지: 패들이 떼진 것으로 읽힌 뒤 0.3초간 오픈파일럿 SCC 출력을 끈 상태로 둡니다. 누르고 있는 패들이 잠깐 0으로 읽혀도 다시 켜지지 않습니다.

그 밖:

- 신호 정지: 신호 정지(`e2eStop`)로 3m/s 미만까지 감속 중에는 초록·꺼짐 프레임이 정지를 끝내지 않습니다. 정지한 뒤 초록불이면 전처럼 출발합니다.
- 당근레이더: 카메라 앞차가 튄 뒤 3프레임 동안, 움직이는 중앙 전방 트랙보다 3~40m 가까운(자차 쪽) 새 정지 레이더 트랙은 바로 앞차로 잡지 않습니다. 정지 물체 확인을 거쳐야 합니다.
- 현대·기아 조향: 조향 중 0.3초보다 짧은 운전자 토크는 반복 오버라이드로 세지 않아 조향 복귀 시간이 늘지 않습니다.
- CAN 오류 경고: 두 번째 줄에 타임아웃된 메시지 이름을 최대 2개 표시합니다.
- 빌드: 빌드 중 전원이 끊기면 다음 부팅 때 Rebuild All을 요청합니다. comma four는 실패한 빌드의 빈 오브젝트 파일을 지우고 캐시 없이 한 번 더 빌드합니다.
- panda: 거부된 송신의 디버그 출력은 초당 1번으로, pandad의 디버그 읽기는 호출당 버퍼 1개로 제한합니다. 출력 폭주로 panda가 SILENT 되는 것을 막습니다.

## 위험도별로 접근하기

### 비교적 쉽게 되돌릴 수 있는 설정

- 화면 정보, 경로 모양·색상
- 밝기와 사운드
- 즐겨찾기와 프로필

### 주행 동작을 바꾸는 설정

- 상시 조향과 오토인게이지
- 버튼 모드와 자동 턴
- 커브·카메라·신호 감속
- 차간거리, 정지와 가감속 튜닝
- 조향 지연, 평활화와 토크 계수

### 차량 구성을 확인해야 하는 설정

- `HyundaiCameraSCC`, `CanfdHDA2`
- `EnableRadarTracks`, `RadarTrackFlip`, `EnableCornerRadar`, `CarrotRadarMode`, `CarrotRadarCutInSensitivity`
- `SpeedFromPCM`, `DisableMinSteerSpeed`
- `LateralTorqueCustom`, `CustomSteer*`
- `DriverMonitoringMode`

## 신호보조 모드 (시험)

`SignalAssistMode`의 기본값은 `0`입니다. `0`은 신호보조 인식·표시·제어를 모두 끄고, `1`은 주행 중 인식·표시·알림과 정차 중 적색 출발 제한을 사용하며, `2`는 여기에 주행 중 감속 준비를 추가합니다. 모드 `1`과 `2`는 종방향 제어가 비활성인 동안에도 관측 결과를 표시합니다. 테두리는 인식 결과, 가운데 점은 실제 보조 개입을 나타냅니다. 이전 결과는 촬영 시점부터 최대 2초간 흐리게 표시한 뒤 미확인인 회색으로 바뀌며, 이 표시 기억을 제어 입력으로 사용하지 않습니다.

콤마 4(1344×760 카메라)에서는 D단으로 서 있을 때 흐리게 보이는 초록불을 한 번 더 확인하고, 빨간불이 노란 빛무리로만 보였던 등은 지난 화면을 되짚어 초록을 확인해 화면에만 초록으로 보여 줍니다. 출발 제한·감속 준비에는 쓰지 않습니다. P단에 정차해 주행 보조가 꺼져 있으면 영상 분석을 쉬고, 브레이크를 밟거나 P단을 벗어나면 다시 시작합니다.

새 신호 정지는 주행 모델이 속도를 30% 넘게 줄이거나 시속 11km 아래로 멈추려고 할 때 시작합니다. 모드 `1`과 `2`에서는 카메라가 본 등 색에 따라 다음과 같이 가립니다.

- 빨강을 최근 1초 안에 봤으면, 시속 40km 이상에서는 모델의 계획만으로 시작합니다. 그보다 느리면 아래 점수도 높아야 합니다.
- 빨강이 없으면, 시속 35km 이상에서 모델이 0.5초 동안 같은 지점에 멈추려고 하고(속도 40% 넘게 감소 또는 시속 11km 아래) 아래 점수도 높을 때 시작합니다.
- 점수는 차가 그 계획의 끝에서 정말 설지를 나타내며, 실제 주행에서 배운 값입니다. 끝에서 거의 서거나 끝까지 줄이는 계획일수록, 빨강이 보일수록 높습니다. 끝에서 다시 빨라지는 계획(방지턱, 굽은 길), 먼 계획, 제한속도 없는 길은 점수를 낮춥니다. 방향지시등은 점수에 영향을 주지 않습니다. 모드 `0`이나 카메라 인식이 없을 때는 이 점수만으로 가립니다. 패들로 부른 정지에는 쓰지 않습니다.
- 길이 굽어 정지할 곳이 옆으로 5m 넘게 벗어나면, 빨강을 봤을 때만 거리의 4분의 1까지 시작합니다.
- 순정 내비가 제한속도 없는 길(골목, 아파트 단지)이라고 하면 빨강이나 노랑이 있어야 시작합니다. 방향지시등이 켜져 있으면 예외입니다.
- 초록만 보이면 그 앞에 본 빨강은 잊습니다. 초록이 꺼진 지 3초가 안 됐으면 노랑으로 보고, 속도와 관계없이 모델의 계획만으로 시작합니다.
- 이미 시작한 정지에는 적용하지 않습니다.
- 시속 9km 미만에서도 같습니다. 빨강이나 노랑이 없으면 시작하지 않습니다.

신호 정지로 줄이는 중에 가속 페달을 밟으면 정지가 바로 풀립니다. 발을 뗀 뒤에도 카메라의 빨강과 모델의 정지 계획이 0.5초 이어지거나, 앞차 없이 모델이 멈추려는 계획(시속 11km 아래)이 0.5초 이어지면 다시 줄입니다. 3m/s²보다 세게 줄여야 설 수 있으면 다시 잡지 않습니다. 같은 신호에서 한 번 더 밟으면, 곧바로 이어 밟아도, 지나가려는 것으로 보고 10초 동안 다시 잡지 않습니다. 우회전하실 때도 같습니다. 방향지시등만으로는 빨강을 지나가지 않습니다. 크루즈가 꺼져 있을 때 밟은 것은 세지 않고, 크루즈가 꺼지면 이 10초도 끝나므로, 크루즈를 켜면 바로 빨강에 맞춰 줄입니다. 엔진 모드가 크루즈를 스스로 다시 켤 때(`VirtualShiftTest`)는 다릅니다. 정지를 푼 페달을 그때까지 밟고 있고 모두 0.5초 넘게 밟으면, 발을 뗀 때부터 5초 동안 다시 잡지 않습니다. 그 뒤 밟은 때부터 10초가 될 때까지는 정지가 0.5초 이어지고 2m/s² 이하로 설 수 있을 때만 다시 줄입니다.

서 있을 때 빨강 옆의 좌회전 화살표가 0.7초 켜져 있고, 앞차 없이 같은 신호등의 초록을 2초 넘게 보내며 서 있었거나, 주행 모델이 1초 동안 좌회전을 예상했거나(좌회전 차로에서 그렇습니다), 2초 넘게 서 있는 동안 화살표가 켜진 뒤 주행 모델이 가려고 했으면, 출발 제한을 풀고 초록 신호음을 한 번 냅니다. 방향지시등은 필요 없습니다. 차는 주행 모델이 가려고 할 때만 스스로 출발하며, 아니면 가속 페달을 밟으세요. 좌회전 조향은 운전자가 합니다. 화살표가 꺼지면 다시 빨강으로 봅니다.

카메라는 도로보다 0.5도 넘게 높고, 보이는 크기에 비해서도 높이 달려 있고(높이 1픽셀당 0.16도), 벽이나 노란 페인트보다 뚜렷하게 빨간 불만 빨간 신호로 봅니다. 빨간 등이 옆으로 여러 개면 신호로 보지 않습니다. 그래서 브레이크등, 햇빛 받은 벽, 노란 신호등 틀은 대부분 걸러집니다. 도로 전광판과 멀리 있는 빨간 불빛은 아직 빨강으로 볼 수 있습니다.

모드 `1`과 `2`에서는 신호 있는 교차로에서 앞차가 좌회전해 나갈 때 따라가지 않고 차로를 지킵니다. 레인리스 주행, 시속 8~50km에서 왼쪽 조향을 최대 3초 동안 차로에 맞춰 제한합니다. 최근 8초 안에 초록을 봤고, 방향지시등·내비 회전·차로 변경이 없고, 앞쪽 차선이 최근 4초 동안 왼쪽으로 휘지 않았는데 경로만 차로에서 꺾여 나갈 때 동작합니다. 서 있는 차를 피해 옆으로 비키는 경로는 막지 않습니다. 램프와 굽은 길은 차선이 먼저 휘므로 달라지는 것이 없고 방향지시등도 필요 없습니다. 방향지시등을 켜거나 핸들을 왼쪽으로 돌리면 바로 풀립니다.

`NOO 신호 정지선 정차`(`NooSignalStop`)의 기본값은 `1`입니다. NOO 보조 출력(`noo_aux`)이 있는 모델일 때만 동작하며, 모델이 본 신호등 색과 정지선 거리로 정지선 2m 앞에 멈춥니다. 빨강은 확률 0.9 이상만 빨강으로 보고, 정지선은 3번 이어 보여야 쓰며(보이지 않는 동안은 차 속도로 이어 계산, 보지 못한 채 40m를 달리면 버림, 20m 안으로 가까워진 정지선은 지나갈 때까지 건너편 정지선으로 바꾸지 않음), 모델 거리가 몇 m씩 흔들리므로 가장 새 거리를 그대로 씁니다. 빨강이 0.2초·4프레임 이어지고 정지선이 80m 안이면서 3m/s² 이내로 설 수 있을 때 시작하고(너무 가까우면 시작하지 않음), 초록이 0.5초 이어지면 해제합니다. 가속 페달을 밟으면 그 신호만 해제되고, 빨강이 3초 안 보이거나 초록을 확인하거나 그 정지선을 지나 30m 이상 달린 뒤에 다시 잡습니다(비보호 좌회전은 가속 한 번). 브레이크는 해제가 아닙니다. 달리는 중 신호를 2초 놓치면 해제하지만, 정지선에 서 있을 때는 초록이나 가속까지 계속 섭니다. 회전 안내는 그 지점이 이 정지선의 교차로(정지선 뒤 -10~50m, 정지선이 없으면 60m 안)일 때만 씁니다: 좌회전·유턴은 좌회전 화살표가 있으면 초록, 화살표 없는 직진 초록은 빨강으로 보고, 우회전은 신호를 무시합니다. Tesla 는 CAN 정지선 정차를 그대로 씁니다. 모델 값은 `nooAux`, 결정은 `nooStop`(이유 `stopping`·`holding`·`green_released`·`driver_released`·`too_late`·`signal_lost` 등)으로 기록됩니다. 실차 미검증 시험 기능입니다.

`NOO 차선 실선 자동변경 금지`(`NooLaneLineGuard`)의 기본값은 `0`(끔)입니다. 12-09 실차(00000d14)에서 보조 머리가 자동 차선변경 요청의 70~100%를 실선으로 봐서 막았기 때문입니다. NOO 보조 출력(`noo_aux`)이 있는 모델(N16 KR NOO2)이 본 좌우 차선 종류(실선·점선·노란선, 약 0.7초 평활, 0.6 이상에서 막고 0.4 아래나 점선이면 풂)로, 실선이나 노란선 쪽 차선변경을 시작하지 않고 기다리게 합니다. 점선이 되면 그대로 시작합니다. `1`은 자동 차선변경(ATC·내비·포켓·carrot 명령)만, `2`는 운전자 깜박이 차선변경도 막고, `0`은 끕니다. 이미 시작한 차선변경은 멈추지 않습니다. 보조 출력이 없거나 끊긴 프레임은 막지 않습니다. 기존 `LaneLineCheck`(차량 CAN 차선 종류)는 그대로 함께 동작합니다. 추정 차로(`laneIndex`: 왼쪽 노란선 1초 = 1차로, 오른쪽 흰 실선 1초 + TMAP 차로 수 = 끝 차로, 이후 차선변경 횟수로 ±1, 차선변경 중과 끝난 뒤 3초는 다시 정하지 않음)는 기록만 하고 제어에 쓰지 않습니다. 모두 `nooAux`(`leftLine`·`rightLine`·`leftBlock`·`rightBlock`·`lineProbs`·`laneIndex`·`mapLane`·`laneChanges`)에 기록됩니다. 회전 desire 시점(인식기 정지선·TMAP)은 바꾸지 않습니다. 보조 머리 정지선·선으로 회전을 보류하던 시험은 12-09 실차에서 회전을 막아(정지선 8~24m 흔들림, 우회전 직전까지 오른쪽 실선 0.97~0.99) 껐습니다. 실차 미검증 시험 기능입니다.

신호보조는 1344×760 도로 카메라(OS04C10) 기준으로 만들어졌습니다. 1928×1208 도로 카메라(AR0231·OX03C10, comma 3·3X 대부분)에서는 영상을 1344 폭으로 줄이고 가운데 760줄을 써서 같은 시야로 맞추고, 거리 계산의 초점거리는 2648×1344/1928(약 1846px)을 씁니다. 같은 fcamera 정지 사건 평가에서 이 인식기는 낮 정지 중 적색 68%, 야간 정지 중 적색 47%를 맞혔습니다.

[모델 속도 감속 보조](speed-deceleration.md#model-v-signal-decel)(`ModelVSignalDecel`)는 openpilot이 가감속을 제어하는 모든 차종의 폐쇄 코스 시험용입니다. 기본은 꺼짐입니다. 신호보조 2와 신호감지를 켠 상태에서 별도로 켜면 커브 진입 시 적색 신호와 모델의 감속 예측을 함께 확인해 최대 3초간 감속을 돕습니다. 직접 끌 때까지 다음 주행에도 유지되므로 공도 진입 전에 끄세요. 오감속이나 미감지가 가능하므로 정지가 필요하면 직접 제동하세요.

정차 중 적색 출발 제한은 5km/h 이하의 정차·저속 출발 구간에서만 유지합니다. 5km/h를 넘으면 이전 정지 기억을 해제하므로, 출발 후 앞차 인식이 끊겨도 그 기억으로 다시 정지시키지 않습니다. 이는 녹색 확인이나 가속 허가가 아니며, 기존 모델·앞차 제어와 운전자가 지정한 정지는 유지됩니다.

모드 `2`는 앞차·페달 조작·회전이 없고 속도가 5km/h 초과, 82km/h 미만일 때 유효한 적색을 확인하면 약 −0.5m/s²를 향해 점진적으로 감속을 요청합니다. 야간에는 두 개 이상의 적색 램프가 같은 방향에 지속해서 보이고 도로 범위의 지지를 얻어야 하며, 신호등 외곽 크기를 정지거리로 사용하지 않습니다.

적색 증거가 없어지거나 녹색과 충돌하면 감속 준비를 해제합니다. 정지선까지의 제어는 기존 주행 모델이 담당하므로, 이 시험 기능이 모든 적색 신호의 감속·정지를 보장하지는 않습니다.

## 안전한 변경 순서

1. Carrot Web에서 현재 값을 확인합니다.
2. 기준 프로필과 파일 백업을 모두 만듭니다.
3. 변경할 파라미터 이름, 이전 값과 변경 이유를 기록합니다.
4. 한 번에 한 항목만 `unit` 한 단계만큼 바꿉니다.
5. 재부팅 안내가 나오면 차량이 꺼진 오프로드 상태에서 재부팅합니다.
6. 허용된 시험 환경의 같은 조건에서 결과를 반복 확인합니다.
7. 나빠지거나 판단하기 어렵다면 즉시 이전 값 또는 기준 프로필로 복원합니다.

조향과 가감속의 실제 조정 순서는 [튜닝 입문](https://github.com/ajouatom/openpilot/wiki/Guide-Tuning)을 참고하세요.

### carrot-wip의 Nav 지도와 목적지

Carrot Web의 **도구 → Nav Map / 내비 지도**에서 지도를 보고 목적지를 검색·선택하거나 취소합니다. **설정 → 네트워크 → Mapbox**에 Public 키를 먼저 등록하세요. Secret 키는 이 기능에 필요하지 않습니다. 목적지는 재시작 후에도 유지합니다. Waze 제한속도·단속 정보와 Mapbox 경로·회전 안내를 함께 사용할 수 있습니다. 당근내비가 연결되면 당근내비 속도·TBT·경로를 우선하며, 당근내비 경로가 비어 있어도 저장된 Mapbox 경로를 섞어 쓰지 않습니다.

지도는 onroad에서 위치와 안내가 유효할 때 생성됩니다. USB 화면은 `ClusterHudScreenMode=7`로 주행 화면 오른쪽에 같은 이미지를 표시합니다. N16 Nav는 eGPU와 Jetson 모두에서 내비 경로 입력을 사용합니다. Springbock NOO v8은 Jetson에서만 사용합니다. Flip Flop, Light speed, Light speed 2, 일반 Springbock은 NOO를 지원하지 않으며 내부 모델(CD210, Cheddar, POPv2, North Dakota 또는 DTR6, 당근웹에서 선택)과 운전자 감시 모델은 별도로 유지됩니다. Mapbox 검색·경로·타일은 네트워크와 사용 가능한 계정/키가 필요하며, 저장 가능한 검색 결과를 요청하므로 Permanent Geocoding 권한이 필요합니다. [설계·검증 범위](../../nav_model_integration_20261012.md)를 참고하세요.
# 앞차 브레이크등 관찰 (시험)

`dev-md` 후보는 준비 중 호환 호스트에 저장된 Wi-Fi 프로필을 비공개 연결로 전달할 수 있습니다. 암호는 상태 파일이나 로그에 남기지 않습니다. 호스트 준비와 검증된 레거시 모델 전송은 오프로드에서 진행하며 케이블이 분리되면 중단합니다.

이 설정은 표시·기록용이며 감속, 정지 또는 출발을 명령하지 않습니다.
새 Params 키를 사용하므로 업데이트 후 정상 빌드가 필요합니다.
현재 도로 카메라는 20fps 입력입니다. 처리 지연 개선과 전체 검출 20Hz
달성은 다른 검증 항목이며, 이번 변경으로 20Hz 또는 50Hz 검출을 보장하지 않습니다.

## 깜박이 자동제어 (시험 브랜치)

`AutoBlinkerControl` — 설정 > [Joongyu Lab](#joongyu-lab) > 방향지시등 설정 > [CAN-FD] 외부장치 Jetson·B1. 기본값은 0입니다. 외부 출력은 기존 지원 USB2CAN·B1 조합을 사용합니다. 크루즈 CANCEL을 누르면 자동 깜빡이 요청과 유지가 중단됩니다. 주차 중 핸들을 돌려도 새로 켜지지 않으며, SET/RES 또는 +/−로 기존 크루즈 취소 상태를 해제하면 새 동작부터 재개합니다. 직접 쓰는 레버와 블루투스 깜빡이 버튼은 계속 사용할 수 있습니다.

USB2CAN·BT2CAN에서 전송 승인과 점등을 확인한 TBT 유지에는 기존 수신기 driver_override 처리가 적용됩니다. Panda/SPAS에서 확인한 실제 레버 조작은 TBT 유지도 종료합니다.

ATC 회전은 audioTurn에서 시작하고 정차 중에도 유지합니다. D단 완전 정지에서는 횡제어 허용·고장 없음이 확인되면 새 안내를 받을 수 있습니다. 수신기가 전송 완료를 확인했는데 양쪽 램프가 1.5초 이상 계속 꺼져 있으면 최초 미점등도 포함해 해당 회전에서 한 번만 재요청합니다. 운전자 취소·통신 이상·전송 미확인에는 재요청하지 않습니다. 앞선 회전 중 들어온 반대 방향 안내는 최대 3초 보관하며, 실제 회전 완료 후에만 넘깁니다.

유효한 TBT 지점 좌표와 차량 GPS가 있으면 해당 지점을 가까이 지나 회전했는지 확인해 종료를 보완합니다. 회전하지 않고 지점을 충분히 지나 직진이 지속되면 자동 취소하며 같은 audioTurn은 재실행하지 않습니다. 위치 정확도·연속성·진행 방향을 확인하므로 GPS 불량, 좌표 미제공, 굽은 접근로에서는 이 위치 기반 취소를 사용하지 않습니다. 최신 내비가 안내 종료·경로 이탈을 알리면 자동 요청도 해제합니다. 실제 램프 및 도로 동작은 추가 확인이 필요합니다.

### 동작

지원하는 젯슨 USB-CAN/B1 차량에서 실제 램프를 제어합니다. 순정 레버를 조작하면 해당 요청을 중단합니다.

- **0:** 자동제어를 끄고 블루투스 원터치는 유지합니다.
- **1:** 5km/h 이하에서 블루투스로 켠 신호를 회전 완료까지 유지하고, ATC audioTurn 알림 시점부터 교차로 정차 중에도 유지하며 실제 회전 후 핸들이 중앙으로 돌아오면 자동 해제합니다.
- **2:** 1번에 더해 ATC 차선변경이 실제 시작된 뒤 완료될 때까지 점멸합니다. 대기 중에는 켜지 않습니다.

### 사용

블루투스 버튼을 왼쪽/오른쪽 방향지시등 켜기로 매핑합니다. 유지 중 같은 버튼은 취소, 반대 버튼은 방향 전환입니다.

정차 상태에서 점등과 취소를 먼저 확인합니다. 기본 원터치는 주행 중에도 사용할 수 있으며, 이 설정은 조향이나 차선변경 승인 조건을 바꾸지 않습니다.

### 참고

블루투스 회전 완료는 해당 방향 조향각 30도 이상을 확인한 뒤 주행 중 10도 이내로 0.4초 돌아온 상태로 판단합니다. 출발만으로 해제하지 않으며, 최대 유지 시간은 5분입니다. ATC 턴은 주행 중 해당 방향으로 차체 방향이 20도 이상 변한 것도 확인합니다. 정차나 턴 desire 종료만으로는 해제하지 않습니다. 조향 허용이 유지되는 동안만 기다리며, 운전자 취소·내비 취소(회전 진입 전)·입력 만료는 계속 반영합니다.

USB-CAN은 최초 점멸만 요청하고 기존 차량 깜박이 유지 기능을 사용합니다. 입력·차량 상태·통신이 끊기면 유지 요청은 만료됩니다. 반대 방향을 빠르게 누르면 현재 순정 점멸이 끝난 뒤 가장 최근 요청을 실행하며, 대기는 최대 3.2초입니다. 유지 취소 후에도 순정 잔여 점멸이 끝날 수 있습니다. 실제 램프 입력에 기존 차로변경 설정이 반응할 수 있습니다.

점등이 확인되지 않은 유지 시작 요청은 4초 후 버리므로 다음 버튼 입력은 새 요청으로 처리합니다.

ATC 세부 설정의 `AutoTurnControlRightLaneChange`는 1·2번 모드에서 10km/h 이상이면서 TBT 우회전·우측 분기까지 설정 거리 이내인 구간에서 턴 시작 전까지 우측 실물 깜박이를 켜는 선택 기능입니다. 지원 USB2CAN 깜박이 구성과 우측 차선·유효한 차량 BSD와 우측 전방의 현재 및 3초 예측 거리 5m 조건이 필요하며, 기존 수동·블루투스 차선변경 동작은 유지됩니다. 거리 설정의 최대값은 2000m이며 일반도로·도로 정보 미확인 시에는 최대 500m로 제한합니다. 자세한 내용은 [차선변경](lane-change.md)을 참고하세요.

ATC 차선변경 음성은 실제 시작 시점에 나옵니다. 같은 방향의 내비 안내가 있어도 운전자가 일반 깜박이로 시작한 차선변경에는 이 음성이 나오지 않습니다.

`ManualTurnIndicator`는 운전자가 같은 방향으로 조향하고 차체가 회전할 때 깜빡이를 요청합니다. 핸들이 42도 이상이고 조작 시작 때보다 22도 이상 돌아가야 합니다. 다음 턴은 직전 표시의 마지막 유지 시점에서 2초가 지나고 양쪽 램프가 연속 1초 꺼진 뒤 감지합니다. 기본은 꺼짐이며 주차장 회전도 감지될 수 있습니다. [수동 턴 조건](lane-change.md)

이전 수동 턴이 반대 조향으로 끝나면 10km/h 이상에서 다음 반대 턴의 최근 조향을 제한적으로 이어받습니다. 재점등 직전 0.25초의 각도 변화만 이어받고, 기존 2초 대기·연속 1초 소등 및 현재 같은 방향 조향 조건을 확인합니다. 3초 안에 이어지지 않으면 버리며 기존 새 조향 감지는 별도로 유지합니다.

교차로 차선 위치 변화가 수동 턴 감지를 막지 않도록 처리하며, 정차 확인 중 미세한 음수 차속도 유지합니다. 현재 모델 차선변경 확률은 실제 양쪽 경계의 접근을 함께 확인합니다.

수동 차선 접근은 짧은 경계 흔들림을 0.15초 확인하며, 수동 턴 조건까지 충족되면 같은 점등 요청으로 턴 완료를 추적합니다. 모델 턴 표시는 같은 방향 조향각 15도 이상과 실제 회전 3도/초 이상을 함께 확인합니다.

`ManualLaneChangeIndicator`는 시속 5km 이상에서 수동 차로변경을 감지해 깜빡이를 요청합니다. 최근 조향 의도를 최대 1.5초 기억합니다. 우측은 점등 요청 시 우측 차선에서 도로 가장자리까지 2.5m 이상이어야 합니다. 좌측은 중앙선 분류를 사용하지 않습니다. 바깥 차선 인식 확률은 사용하지 않으며 자동 조향은 요청하지 않습니다. 자세한 조건은 [차로 변경](lane-change.md)을 참고하세요.

`고정 레버 회전 판단(시험)`(`LeverTurnIntent`)의 기본값은 `1`(켬)입니다. 깜빡이 레버를 고정한 채 `BlinkerLatchedTurn` 속도 이하로 교차로에 다가가면 고정 한 번에 한 번만 회전인지 판단합니다. 바로 다음 프레임(약 0.05초 뒤)에도 레버가 같은 방향으로 고정돼 있고 횡제어·차량 상태 등 기존 회전 조건을 모두 통과하면, 그 고정은 원터치 제스처와 같은 좌/우회전이 되어 레버를 놓을 때까지 유지됩니다. 통과하지 못하면 그 판단은 버리고 나중에 다시 넣지 않습니다. 두 번의 주행으로 맞춘 시험 기능이라 새 도로에서는 틀릴 수 있습니다. 끄면 고정 레버는 지금처럼 차선변경이고 판단 기록(`turnIntent`)만 남습니다. `BlinkerLatchedTurn`이 `0`이면 동작하지 않으며, 검증된 레버 방향이 필요해 `CanfdBlinkerKick`을 쓰는 현대 CAN-FD 차량에서만 동작합니다. 자세한 조건은 [차로 변경](lane-change.md)을 참고하세요.

수동 차선변경은 우측 차선과 도로 가장자리 사이의 추정 간격을 세 지점에서 확인합니다. 한 곳이라도 2.5m 미만이거나 확인할 수 없으면 우측 점등을 시작하지 않습니다. 접근 중 여유가 생기면 다시 판단합니다. 점등 후 유지와 수동 우회전에는 이 제한을 적용하지 않습니다. 5km/h 이상, 같은 방향 조향 의도와 실제 차선 접근, 차로 폭·경계 연속성·최근 차선 신뢰도 조건은 유지합니다. 자동조향은 요청하지 않습니다. 2초 이내 끝난 접근 신호 뒤에도 같은 방향의 실제 수동 턴을 별도로 확인해 새 요청을 만들며, 반대 방향의 새 차선접근은 연속 1초 소등 후 다시 확인할 수 있습니다. 운전자 레버·반대 램프·입력 오류·취소가 우선하며 자동조향 피드백 격리는 유지합니다. 좌측 중앙선이나 우측의 넓은 갓길에서도 켜질 수 있고, 실제 차로가 있어도 간격이 좁게 추정되면 늦게 켜지거나 켜지지 않을 수 있습니다.

기존 수동 점등 중 최근 0.25초 안에 경계 0.5m 이내까지 접근했다면, 경계가 잠깐 물러나는 현상을 최대 0.25초 확인합니다. 양쪽 차선의 같은 방향 재배정이 확인된 Panda/SPAS 요청은 기존 첫 송신 기준 최소 2초를 적용하고, 재점등 대기는 확인된 차선 넘김 시점을 기준으로 계산합니다. 실제 반대 조향·레버·입력 오류는 즉시 취소합니다. 신뢰도가 낮은 대상 경계가 멀어져도 반대편 경계와 운전자 조향이 접근을 뒷받침하면 최대 3초 안에 안정된 차로를 확인하며, 반대 조향·입력 오류는 유지하지 않습니다.

짧은 접근 취소 후 복구를 제외하면 수동 차선변경 깜박이는 이전 요청 후 최소 3초·연속 1초 소등과 새로운 조향/접근 조건을 확인한 뒤 재요청합니다. 자동 조향 피드백 보호는 최소 12초 유지합니다.

ATC 재요청이 실행되면 새 요청부터 점등 확인 제한 4초를 다시 적용합니다. 최초 요청부터 전체 유지 상한 5분은 연장하지 않습니다.

`ModelDesireIndicator`와 `ModelPathIndicator`는 표시 전용인 별도 기본 꺼짐 옵션입니다. TBT 턴의 거리 유지와 각 기능의 시작·종료 조건은 [차로 변경](lane-change.md)을 참고하세요.

수동 깜박이는 차선 접근 속도로 0.3초 뒤를 예측하되, 중심에서 경계까지의 기준을 최대 0.3m만 앞당깁니다. 속도·조향 의도·경계 연속성 조건은 유지합니다.

TBT 턴은 실제 회전 진입을 확인한 뒤 주행 중 핸들이 ±20도 안으로 돌아오면 30m 이동을 기다리지 않고 유지 요청을 끝냅니다. 턴 진입 전 신호 대기에서는 유지하며, 자세한 조건은 [차로 변경](lane-change.md)을 참고하세요.

ATC 세부 설정의 우회전 자동 차선변경 거리는 0m에서 꺼지며 50m 단위로 최대 500m까지 선택합니다. 기존 켜짐 설정은 재시작 시 250m로 전환합니다.
