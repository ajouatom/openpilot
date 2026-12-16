# TUNA-RUST 한국어 설정 사전

[위키 홈](README.md) · [지도](Map.md) · [계기판과 감속](Driving.md) · [Jetson과 NOO](Jetson.md) · [원본 로그](Logs.md) · [수동 업데이트](Updates.md)

당근 설정 메뉴에 등록된 **260개 항목**을 기기에 표시되는 이름과 설정 키로 정리했습니다. 브라우저에서 찾기 기능으로 `vNAVI`, `사각지대`, `NOO`와 같은 단어나 설정 키를 검색하세요. 항목 이름의 괄호 속 숫자는 메뉴 제목의 일부이며 현재 기기의 저장값과 다를 수 있습니다.

| 메뉴 | 항목 수 | 주요 내용 |
|---|---:|---|
| [주행 제어](#주행-제어) | 170 | 시작 동작, 버튼, 차량 조향, 커브·턴, 속도와 차간거리 |
| [CCNC 설정](#ccnc-설정) | 7 | 계기판, 차선, 주변 차량과 차로변경 제한 |
| [차량·하드웨어](#차량하드웨어) | 39 | 차종별 기능, 방향지시등, 레이더, 운전자 감시 |
| [화면 표시](#화면-표시) | 35 | 차선·경로, 주행 화면과 외부 HUD |
| [시스템](#시스템) | 9 | 녹화, 전원, 네트워크, 소리와 소프트웨어 |

목록은 [이 브랜치의 설정 파일](../../openpilot/selfdrive/carrot_settings.json)에 맞췄습니다. 차종, 장치 사양과 다른 옵션에 따라 일부 항목은 숨겨지거나 작동하지 않습니다. 시험·진단 항목도 포함합니다. 여기서는 각 항목의 용도만 설명하며 튜닝값을 권장하지 않습니다.

## 주행 제어

### 시작·오토 → 시작 동작

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 상시 조향<br>`AlwaysLateral` | 크루즈가 꺼져 있어도 시스템 준비 확인 후 조향 보조를 허용할지 정합니다. |
| 오토인게이지<br>`AutoEngage` | 주행을 시작할 때 조향 보조와 크루즈 대기 상태를 어떻게 준비할지 정합니다. |
| 저속조향제한해제<br>`DisableMinSteerSpeed` | 지원 차량의 저속 조향 제한 처리에 쓰는 차종별 옵션입니다. |

### 시작·오토 → 오토크루즈

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 오토크루즈제어(HKG only)<br>`AutoCruiseControl` | 현대·기아·제네시스의 자동 크루즈 진입과 정차 유지 방식을 정합니다. |
| 캔슬 상태 소프트홀드 허용(0)<br>`SoftHoldOnCancel` | 크루즈가 취소된 상태에서도 정차 후 소프트홀드를 허용할지 정합니다. |
| 오토크루즈: 엑셀톡 시작속도<br>`AutoGasTokSpeed` | 가속 페달을 짧게 밟았다 놓는 입력을 인식할 최저 속도입니다. |
| 가속페달 해제 시 크루즈 해제 속도(30)<br>`AutoGasCancelSpeed` | 가속 페달을 놓았을 때 크루즈 해제를 판단하는 속도 기준입니다. |
| 자동크루즈속도 업데이트<br>`AutoGasSyncSpeed` | 가속 페달로 기존 설정속도를 넘었을 때 새 속도를 반영할지 정합니다. |
| 크루즈ON거리(0cm)<br>`CruiseOnDist` | 페달을 놓고 앞차에 접근할 때 크루즈 진입을 판단하는 거리입니다. |

### Tesla 전용 → Tesla 기능

| 화면에서 보이는 항목 | 기능 |
|---|---|
| Tesla 자동 방향지시등<br>`TeslaAutoTurnSignals` | 지원하는 Model 3·Y에서 회전 의도와 실제 회전 완료에 맞춰 방향지시등을 제어합니다. |
| Tesla CAN 빨간불 정지<br>`TeslaCanTrafficStop` | 지원하는 Tesla에서 차량이 보낸 신호등 정보를 정지 판단에 사용합니다. |
| Tesla 수동 차로변경 램프<br>`TeslaManualLaneSignals` | 운전자가 차로를 바꿀 때 조향과 점선 인식 결과를 바탕으로 방향지시등을 요청합니다. |
| Tesla 모델 의도 램프<br>`TeslaModelDesireSignals` | 모델이 반복해서 예측한 차로변경 방향과 차선을 대조해 점등을 요청합니다. |
| Tesla 모델 경로 램프<br>`TeslaModelPathSignals` | 모델의 예상 경로가 차로 경계를 넘는지 확인해 점등을 요청합니다. |
| Tesla 자동 속도 휠<br>`TeslaAutoSpeedLimit` | 지원하는 차량에서 차량이 인식한 제한속도를 크루즈 설정속도에 반영합니다. |

### 버튼·프리셋 → 버튼 모드

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 크루즈버튼작동모드(0)<br>`CruiseButtonMode` | 크루즈 버튼을 일반 방식이나 사용자 지정 방식으로 동작시킵니다. |
| 캔슬버튼작동모드(0)<br>`CancelButtonMode` | 취소 버튼이 속도 제어만 해제할지 조향 보조도 함께 해제할지 정합니다. |
| LFA버튼작동모드(0)<br>`LfaButtonMode` | 차로 유지 보조 버튼으로 실행할 작업을 선택합니다. |
| 패들시프트모드(0)<br>`PaddleMode` | 패들 입력을 크루즈·대기·감속 기능과 연결하는 방식을 정합니다. |

### 버튼·프리셋 → 속도 단위

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 크루즈버튼속도단위 확장(10)<br>`CruiseSpeedUnit` | 사용자 지정 버튼 모드 등에서 속도를 바꾸는 큰 단위입니다. |
| 크루즈버튼속도단위 기본(1)<br>`CruiseSpeedUnitBasic` | 짧은 버튼 입력으로 설정속도를 바꾸는 기본 단위입니다. |
| 크루즈버튼롱딜레이(40)<br>`CruiseButtonLongDelay` | 버튼을 누른 뒤 길게 누르기로 인식할 때까지의 시간입니다. |

### 버튼·프리셋 → 버튼 테스트

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 크루즈버튼스팸쏘기(8)<br>`CruiseButtonTest1` | 순정 크루즈 속도 버튼 신호를 한 번에 보내는 시간을 제한합니다. |
| 크루즈버튼스팸쉬기(30)<br>`CruiseButtonTest2` | 순정 크루즈 속도 버튼 신호를 반복할 때 쉬는 시간입니다. |
| 크루즈버튼스팸연속쏘기(1)<br>`CruiseButtonTest3` | 한 묶음으로 전송할 순정 크루즈 버튼 신호의 횟수입니다. |

### 버튼·프리셋 → 속도 프리셋

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 크루즈속도1(30)<br>`CruiseSpeed1` | 사용자 3 모드의 첫 번째 속도입니다. 도로 제한속도에 맞추는 방식도 지원합니다. |
| 크루즈속도2(50)<br>`CruiseSpeed2` | 사용자 3 모드에서 두 번째로 선택할 설정속도입니다. |
| 크루즈속도3(80)<br>`CruiseSpeed3` | 사용자 3 모드에서 세 번째로 선택할 설정속도입니다. |
| 크루즈속도4(110)<br>`CruiseSpeed4` | 사용자 3 모드에서 네 번째로 선택할 설정속도입니다. |
| 크루즈속도5(130)<br>`CruiseSpeed5` | 사용자 3 모드에서 다섯 번째로 선택할 설정속도입니다. |

### 차량 조향 → ONNX 차선·BSD

| 화면에서 보이는 항목 | 기능 |
|---|---|
| ONNX 차선·BSD 인식<br>`ShareData` | 카메라로 차선 종류를 분류합니다. 영상 기반 사각지대 인식은 따로 설정합니다. |
| ONNX 연산 장치<br>`OnnxComputeMode` | 이전 인식기용 설정입니다. TUNA-RUST의 전방 인식은 전방 옵션을 켜면 Jetlink로 요청합니다. Jetson은 주차 상태에서 연결할 때 선택한 전방 모델을 준비합니다. |
| ONNX 시각 BSD<br>`OnnxBsdEnabled` | 광각 영상으로 옆 차량을 인식합니다. 시각 BSD 연산 장치도 선택해야 합니다. 기본은 미사용이며 Jetson 또는 콤마 CPU를 선택할 수 있습니다. 차량 자체 사각지대 감지는 별도로 동작합니다. |
| 차선 신뢰도 기준<br>`OnnxLaneThreshold` | 실선이나 점선으로 판정할 때 요구하는 최소 신뢰도입니다. |
| 차선 계산 간격<br>`OnnxLaneIntervalMs` | 도로 카메라에서 차선 종류를 다시 계산하는 최소 간격입니다. |
| BSD 신뢰도 기준<br>`OnnxBsdThreshold` | 광각 영상의 차량 후보를 사각지대 경고 대상으로 볼 최소 신뢰도입니다. |
| BSD 유지 시간<br>`OnnxBsdSmoothingMs` | 사각지대 인식 결과의 순간적인 변화를 줄이는 시간 설정입니다. |
| BSD 계산 간격<br>`OnnxBsdIntervalMs` | 광각 카메라에서 사각지대 인식을 반복하는 간격입니다. |

### 차량 조향 → 중앙 보정

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 차선치우침 좌우보정(0)<br>`PathOffset` | 차선 기준 주행 경로의 중심을 좌우로 보정합니다. |
| 카메라YAW보정\*0.01deg(0)<br>`CameraYawTrimDeg` | 카메라의 좌우 설치 방향 오차를 보정합니다. |

### 차량 조향 → 조향감

| 화면에서 보이는 항목 | 기능 |
|---|---|
| SteerActuatorDelay(0)<br>`SteerActuatorDelay` | 조향 명령과 차량 반응 사이의 지연을 보상합니다. |
| 무게중심 비율<br>`CenterToFrontRatio` | 앞차축과 차량 무게중심 사이의 거리를 휠베이스에 대한 비율로 지정합니다. |
| LatSmoothSec(13)x0.01<br>`LatSmoothSec` | 급격한 조향 변화가 완만해지도록 입력을 걸러내는 시간입니다. |
| 자동조향일시중지각도(300)<br>`LatSuspendAngleDeg` | 핸들이 크게 돌아갔을 때 자동 조향을 일시 중지하는 각도입니다. |
| CustomSteerRatiox0.1(0)<br>`CustomSR` | 차량의 학습된 조향비와 고정 조향비 중 어느 값을 쓸지 정합니다. |
| CustomSteerRatioRatex0.01(100)<br>`SteerRatioRate` | 학습된 조향비를 사용하는 경우 적용할 보정 비율입니다. |
| 저속 회전 조향 보강 (100)%<br>`TurnCurvGain` | 저속 교차로에서 모델이 요청한 회전 곡률의 반영 크기를 조절합니다. |

### 차량 조향 → 차로 변경 (자동 턴)

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 차선변경 조향토크 사용<br>`LaneChangeNeedTorque` | 차로변경을 시작할 때 운전자의 핸들 조작을 요구할지 정합니다. |
| 차선변경 지연시간x0.1s(0)<br>`LaneChangeDelay` | 방향지시등을 켠 뒤 차로변경을 판단하기까지 기다리는 시간입니다. |
| 차선변경 BSD<br>`LaneChangeBsd` | 사각지대 감지 결과가 차로변경 허용 판단에 미치는 영향을 정합니다. |
| 차선변경 차선판단<br>`LaneLineCheck` | 차선 색상과 실선·점선 구분을 차로변경 판단에 반영합니다. |
| NOO 차선 실선 자동변경 금지(0)<br>`NooLaneLineGuard` | 호환 모델의 보조 출력으로 실선과 황색 경계 방향의 자동변경을 제한합니다. T6w5의 보조 출력은 사용하지 않습니다. |
| ATC: AutoTurnControl(0)<br>`AutoTurnControl` | 내비 안내에 따른 회전·차로변경 보조와 속도 조절을 어떤 조합으로 쓸지 정합니다. |
| 우회전 전 자동 차선변경 거리(m)<br>`AutoTurnControlRightLaneChange` | 우회전을 앞두고 차로 이동 준비를 시작할 거리입니다. 도로 종류도 확인합니다. |
| ATC: 턴속도(20)<br>`AutoTurnControlSpeedTurn` | 교차로에서 자동 회전 보조가 사용하는 목표속도입니다. |
| ATC: 시간거리(3)<br>`AutoTurnControlTurnEnd` | 속도와 남은 시간으로 회전 전 감속 완료 위치를 계산할 때 사용합니다. |
| ATC Helper 맵전환(0)<br>`AutoTurnMapChange` | 자동 회전 보조가 동작할 때 지도 화면으로 전환할지 정합니다. |
| ATC 차선변경 BSD 없이 허용<br>`AtcLaneChangeNoBsd` | 해당 방향의 사각지대 정보가 없을 때 자동 차로변경에 적용할 조건입니다. |
| ATC 차로 수 반영(1)<br>`AtcLaneCount` | 회전이나 분기 전에 차로 수를 고려해 준비 거리를 조정합니다. |
| ATC 차로당 차선변경 시간(8)<br>`AtcLaneChangeTime` | 분기 전에 한 차로를 옮기는 데 필요한 예상 시간입니다. |
| ATC 회전 지점 보정(1)<br>`AtcTurnPointShift` | 안내 지점과 실제 회전 위치의 차이를 회전 단계와 감속 계산에 반영합니다. |
| ATC 막힌 차로 양보 감속(0)<br>`AtcGapSeek` | 옆 차로의 차량 때문에 변경을 기다릴 때 공간을 확보하기 위한 감속 기능입니다. |
| ATC 진입로 본선 합류(1)<br>`AtcMerge` | 진입로 주행 이력과 본선 위치를 대조해 합류를 보조합니다. |
| 내비 모델 지도 차량 방향(2)<br>`MapCarHeading` | 내비 모델에 보내는 흑백 지도에서 차량 위치와 진행 방향을 맞추는 기준입니다. |
| 내비 모델 안내 명령(0)<br>`NavModelCommand` | 모델에 전달할 47개 내비 안내값의 형식을 선택합니다. 지도 이미지는 별도로 처리합니다. |

### 차량 조향 → 레인리스/레인모드

| 화면에서 보이는 항목 | 기능 |
|---|---|
| \*LATMPC.PathCost(200)<br>`LatMpcPathCost` | 차선 기준 경로를 따라가는 데 부여하는 가중치입니다. |
| \*LATMPC.MotionCost(7)<br>`LatMpcMotionCost` | 예측한 진행 방향을 따라가는 데 부여하는 가중치입니다. |
| \*LATMPC.AccelCost(120)<br>`LatMpcAccelCost` | 커브에서 좌우 가속의 크기를 제한하는 가중치입니다. |
| \*LATMPC.JerkCost(4)<br>`LatMpcJerkCost` | 좌우 가속이 갑자기 바뀌는 것을 줄이는 가중치입니다. |
| \*LATMPC.SteerRateCost(7)<br>`LatMpcSteeringRateCost` | 조향 속도의 변화에 적용하는 가중치입니다. |
| \*LATMPC.InputOffset(4)<br>`LatMpcInputOffset` | 예측 경로를 조향 계산에 반영하는 시점을 보정합니다. |
| 레인모드: 속도(0)<br>`UseLaneLineSpeed` | 차선을 따라가는 모드를 적용할 속도 기준입니다. 모델의 예상 속도도 확인합니다. |
| 레인모드: 커브속도(0)<br>`UseLaneLineCurveSpeed` | 곡선에서 차선 기준 주행을 유지할 수 있는 속도 기준입니다. |
| 레인모드: 차선조절옵셋 (0)cm<br>`AdjustLaneOffset` | 도로 경계나 커브 안쪽으로 주행 경로를 보정합니다. |
| 레인리스: 차선중앙 보정 (0)%<br>`LanelessCentering` | 차선에 고정하지 않고 주행할 때 한쪽으로 치우친 경로를 중앙 쪽으로 보정합니다. |
| Jetlink 차선변경 보강 (100)%<br>`JetlinkLaneChangeBoost` | 지원하는 Jetlink 모델의 차로변경 조향에서 도로 굽이 영향을 구분해 반영합니다. |
| 포켓차로 앞 차로 유지 (0)%<br>`PocketLaneHold` | 왼쪽 회전 전용 차로가 열릴 때 기존 차로를 따라가도록 오른쪽 경계를 참고합니다. |
| Jetlink 주행 중 합류(1)<br>`JetlinkJoinDriving` | 외부 모델이 준비된 뒤 주행 판단을 넘기는 시점과 조건을 정합니다. |

### 차량 조향 → 고급 토크 → 토크 계수

| 화면에서 보이는 항목 | 기능 |
|---|---|
| NNFF 토크 제어<br>`NNFF` | 대응하는 토크 조향 차량에서 신경망 기반 예측 보정을 사용합니다. |
| \_LateralTorqueCustom(0)<br>`LateralTorqueCustom` | 토크 제어의 가속도·마찰 보정값을 직접 지정할지 정합니다. |
| \_LateralTorqueAccelFactor\*0.001(2500)<br>`LateralTorqueAccelFactor` | 횡가속도에 대응하는 조향 토크를 계산할 때 쓰는 계수입니다. |
| \_LateralTorqueFriction\*0.001(100)<br>`LateralTorqueFriction` | 미세 조향을 할 때 조향 장치의 마찰을 보상합니다. |
| \_LateralTorqueKp\*0.01(100)<br>`LateralTorqueKpV` | 현재 조향 오차에 반응하는 정도입니다. |
| \_LateralTorqueKi\*0.01(10)<br>`LateralTorqueKiV` | 누적된 조향 오차를 줄이는 보정 계수입니다. |
| \_LateralTorqueKf\*0.01(100)<br>`LateralTorqueKf` | 예상되는 조향량을 미리 반영하는 계수입니다. |
| \_LateralTorqueKd\*0.01(0)<br>`LateralTorqueKd` | 조향 오차가 변하는 속도에 반응하는 계수입니다. |

### 차량 조향 → 고급 토크 → 조향 제한

| 화면에서 보이는 항목 | 기능 |
|---|---|
| \_CustomSteerMax(0)<br>`CustomSteerMax` | 지원하는 토크 조향 차량에서 요청하는 조향 토크의 상한입니다. |
| \_CustomSteerDeltaUp(0)<br>`CustomSteerDeltaUp` | 핸들을 감을 때 토크가 커지는 속도를 제한합니다. |
| \_CustomSteerDeltaDown(0)<br>`CustomSteerDeltaDown` | 핸들을 풀 때 토크가 줄어드는 속도를 제한합니다. |
| \_CustomSteerDeltaUpLC(0)<br>`CustomSteerDeltaUpLC` | 차로변경 중 일시적으로 적용하는 조향 토크 증가 한도입니다. |
| \_CustomSteerDeltaDownLC(0)<br>`CustomSteerDeltaDownLC` | 차로변경 중 일시적으로 적용하는 조향 토크 감소 한도입니다. |

### 속도·감속 → 과속카메라

두 내비의 카메라 감속 완료 시간은 각각 3~20초 범위에서 1초씩 조정합니다. 값을 높이면 카메라에서 더 먼 지점에서, 낮추면 더 가까운 지점에서 목표속도에 도달하도록 계산합니다. 실제 감속 시작 시점은 현재 속도와 감속률에 따라 달라집니다. 커브·방지턱 감속과 거리 보정은 별도입니다.

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 차량 내비 CAN 감속 적용 모드<br>`VehicleNaviCanControl` | 외부 안내가 없을 때 순정 내비가 보내는 카메라·방지턱 거리의 적용 범위를 정합니다. |
| 차량 내비 어린이보호구역 30km/h 제한<br>`VehicleNaviSchoolZoneControl` | 순정 내비가 알리는 어린이보호구역의 제한속도를 반영합니다. |
| 차량 내비 감속 중지 요청<br>`VehicleNaviDecelCancel` | 순정 내비 감속 중 운전자의 감속 중지 요청을 어떤 경우에 반영할지 정합니다. |
| 감속 중지: 박스형 카메라<br>`VehicleNaviDecelCancelBox` | 박스형 카메라로 분류한 안내를 감속 중지 검토 대상에 포함할지 정합니다. |
| 감속 중지: 이동식 단속 구간<br>`VehicleNaviDecelCancelMobileZone` | 이동식 단속 구간에 대한 감속 중지 요청을 구분합니다. |
| 감속 중지: 과속방지턱<br>`VehicleNaviDecelCancelBump` | 과속방지턱에 대한 감속 중지 요청을 구분합니다. |
| 감속 중지: 과속카메라 종류 미탐지 건 \[실험\]<br>`VehicleNaviDecelCancelUnknown` | 카메라 종류를 확인하지 못한 경고를 구분해 처리하는 시험 기능입니다. |
| 감속 중지: 경고 조기 시작 보정 \[실험\]<br>`VehicleNaviDecelCancelEarlyWarning` | 순정 내비가 일찍 경고를 시작하는 경우를 보정하는 시험 기능입니다. |
| 차량 내비 구간단속 평균속도 제어<br>`VehicleNaviSectionAvgControl` | 순정 구간단속 안내와 구간 평균속도를 함께 고려합니다. |
| 차량 수신 과속카메라 감속(항상 적용)<br>`VehicleSpeedCameraControlMode` | 차량이 전송한 카메라 단속속도를 자동 감속 계산에 적용하는 방식입니다. |
| 차량 과속카메라 가상거리 시간(6.0초)<br>`VehicleSpeedCameraDistanceTime` | 차량이 거리 없이 단속속도만 보낼 때 예상 거리를 계산하는 시간입니다. |
| 네비게이션감속모드(2)<br>`AutoNaviSpeedCtrlMode` | 외부 내비의 카메라·방지턱 등 어떤 종류의 안내를 감속에 사용할지 정합니다. |
| 외부내비 카메라 감속 완료 시간(6초)<br>`AutoNaviSpeedCtrlEnd` | 당근앱·티맵·네이버 등 외부내비용입니다. 웹 초기화 값은 6초, Params 최초값은 7초입니다. |
| 순정내비(vNAVI) 카메라 감속 완료 시간(7초)<br>`VehicleNaviSpeedCtrlEnd` | 순정내비용입니다. 기본값은 7초이며 기존 사용자는 첫 업데이트 때 외부내비 저장값을 한 번 복사한 뒤 독립적으로 조정합니다. |
| 후면단속 통과 후 유지 거리(m)<br>`AutoNaviRearCameraHoldDistance` | 외부 내비가 후면단속을 안내한 지점을 지나서도 속도 제한을 유지할 거리입니다. |
| 과속카메라 감속율 x0.01m/s^2(120)<br>`AutoNaviSpeedDecelRate` | 카메라와 방지턱에 접근할 때 사용하는 감속 곡선의 기울기를 조정합니다. |
| 과속카메라 제한속도적용율(105)%<br>`AutoNaviSpeedSafetyFactor` | 도로 제한속도로 카메라 접근 목표속도를 계산할 때 적용하는 비율입니다. |
| 네비알림 카운트다운 방법<br>`AutoNaviCountDownMode` | 연결된 내비의 남은 거리를 기준으로 안내음을 내는 방식을 선택합니다. |

### 속도·감속 → 제한속도

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 도로제한속도맞춤(-1)<br>`AutoRoadSpeedLimitOffset` | 도로 제한속도를 따라갈 때 설정속도에 적용하는 차이를 정합니다. |
| 자동도로제한속도감속 (50)%<br>`AutoRoadSpeedAdjust` | 제한속도가 달라졌을 때 새 제한을 반영하는 정도입니다. |
| 자동속도증가 (100)%<br>`AutoSpeedUptoRoadSpeedLimit` | 앞차를 따르며 자동으로 설정속도를 높일 수 있는 범위를 도로 제한속도에 맞춰 제한합니다. |

### 속도·감속 → 방지턱

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 사고방지턱 감속완료시간시점(1s)<br>`AutoNaviSpeedBumpTime` | 과속방지턱에 도달하기 전에 감속을 완료할 여유시간입니다. |
| 과속방지턱 속도(35Km/h)<br>`AutoNaviSpeedBumpSpeed` | 과속방지턱에 접근할 때의 목표속도입니다. |
| 방지턱 감속 조기 종료 거리(200cm)<br>`AutoNaviSpeedBumpEndDistance` | 사용 중인 내비의 남은 거리를 기준으로 방지턱 감속을 끝내는 위치를 조절합니다. |

### 속도·감속 → 커브·턴

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 커브속도 조절비율(100%)<br>`AutoCurveSpeedFactor` | 모델이 예상한 커브에서 허용할 횡가속도와 목표속도 계산에 쓰는 비율입니다. |
| 커브속도 최저속도(30)<br>`AutoCurveSpeedLowerLimit` | 일반 커브 감속 후보에 적용하는 속도 하한입니다. |
| 교차로 회전 최저속도(0)<br>`AutoCurveSpeedTurnLowerLimit` | 자동 회전 보조의 교차로 회전 단계에서만 사용하는 별도의 속도 하한입니다. |
| 턴속도제어방법<br>`TurnSpeedControlMode` | 곡선 감속을 판단할 때 카메라 예측과 내비 경로 중 어떤 정보를 사용할지 정합니다. |
| 경로턴속도반영비율(100%)<br>`MapTurnSpeedFactor` | 내비 경로의 굽이로 계산한 목표속도에 적용하는 비율입니다. |
| 모델 주행속도 적용 비율<br>`ApplyModelSpeed` | 모델이 예상한 주행속도를 반영하는 정도입니다. |
| vNAVI 경로주행<br>`VehicleNaviRouteDrive` | 순정 내비의 회전·진출 방향과 거리를 지도에서 대조합니다. 긴 화면 표시선과 모델 입력은 별도로 계산합니다. |
| 차량 내비 커브 감속 제어<br>`VehicleNaviCurveControl` | 지원 차량의 순정 내비가 보낸 전방 곡선 정보를 속도 계산에 반영합니다. |
| 목적지 없는 예상 경로(MPP) 커브 감속<br>`VehicleNaviCurveMppControl` | 순정 목적지가 없을 때 차량이 예측한 경로의 곡선도 감속에 사용할지 정합니다. |
| 진출 램프 사전 커브 감속(조건부)<br>`VehicleNaviRampCurveControl` | 순정 진출·곡선 정보와 방향지시등 등 조건을 확인해 램프 접근 속도 후보를 계산합니다. |
| 차량 내비 커브 목표속도 배율(100%)<br>`VehicleNaviCurveSpeedFactor` | 순정 내비의 곡선 목표속도에 적용하는 배율입니다. |
| 차량 내비 커브 감속 완료 여유시간(3초)<br>`VehicleNaviCurveCtrlEnd` | 순정 곡선 지점에 도달하기 전까지 감속을 마칠 여유시간입니다. |
| 차량 내비 분기·합류부 주행 보조<br>`VehicleNaviJunctionAssist` | 가까운 분기·합류 지점에서 가속 상한을 낮춥니다. 이 기능 자체는 제동을 요청하지 않습니다. |

### 속도·감속 → 신호감지

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 신호감지 기능<br>`TrafficLightDetectMode` | 정지 신호와 출발 신호 중 어떤 상태를 감지할지 정합니다. |
| 신호보조 모드 (시험)<br>`SignalAssistMode` | 신호 보조의 인식 결과를 표시·알림·제어 중 어디까지 사용할지 선택하는 시험 기능입니다. |
| NOO 신호 정지선 정차(1)<br>`NooSignalStop` | 호환 모델의 보조 출력에 담긴 신호와 정지선을 정차 판단에 활용합니다. T6w5의 보조 출력은 사용하지 않습니다. |
| 앞차 브레이크등 관찰 (실험)<br>`LeadBrakeLights` | 앞차 중앙 제동등 후보를 영상에 표시하고 관찰하는 시험 기능입니다. |
| TrafficStopDistanceAdjust(-150)<br>`TrafficStopDistanceAdjust` | 신호에 멈출 때의 목표 정지 위치를 보정합니다. |

### 크루즈·차간 → 가속 성향 → 드라이브 모드

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 드라이브모드:(3)<br>`MyDrivingMode` | 가속 한도와 앞차를 따르는 간격·응답을 묶어 주행 성향을 선택합니다. |
| 드라이브모드: 자동<br>`MyDrivingModeAuto` | 정지 차량 접근과 서행 상황에 따라 주행 모드를 전환합니다. |

### 크루즈·차간 → 가속 성향 → 속도별 가속값

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 가속도설정 0 : 0km/h(160)<br>`CruiseMaxVals0` | 정지 상태에서 출발할 때와 시속 10km까지의 가속 한도를 정합니다. |
| 가속도설정 1 : 10km/h(160)<br>`CruiseMaxVals1` | 시속 10~40km 구간의 가속 한도를 정합니다. |
| 가속도설정 2 : 40km/h(120)<br>`CruiseMaxVals2` | 시속 40~60km 구간의 가속 한도를 정합니다. |
| 가속도설정 3 : 60km/h(100)<br>`CruiseMaxVals3` | 시속 60~80km 구간의 가속 한도를 정합니다. |
| 가속도설정 4 : 80km/h(80)<br>`CruiseMaxVals4` | 시속 80~110km 구간의 가속 한도를 정합니다. |
| 가속도설정 5 : 110km/h(70)<br>`CruiseMaxVals5` | 시속 110~140km 구간의 가속 한도를 정합니다. |
| 가속도설정 6 : 140km/h(60)<br>`CruiseMaxVals6` | 시속 140km 기준의 가속 한도를 정합니다. |

### 크루즈·차간 → 정차·재출발

| 화면에서 보이는 항목 | 기능 |
|---|---|
| StopDistance(600)cm<br>`StopDistanceCarrot` | 차량이 정지할 때 남겨 둘 거리 계산에 쓰는 기준값입니다. |
| 정지시작가속도x0.01(-50)<br>`StoppingAccel` | 정지 제어를 시작할 때의 가속도와 정지 목표 감속을 조정합니다. |
| 정지출발민감도(50)x0.01<br>`VEgoStopping` | 계획 속도로 정지 상태 진입과 재출발을 구분하는 기준입니다. |
| AChangeCostStarting<br>`AChangeCostStarting` | 정지했다가 출발할 때 가속도의 변화 폭을 제한합니다. |

### 크루즈·차간 → 가감속 튜닝

| 화면에서 보이는 항목 | 기능 |
|---|---|
| Long KpV(100)x0.01<br>`LongTuningKpV` | 현재 속도 오차에 반응하는 계수입니다. 현대·기아·제네시스 일반 종방향 제어는 고정값을 사용합니다. |
| Long KiV(0)x0.001<br>`LongTuningKiV` | 속도 오차가 누적됐을 때 보정하는 계수입니다. 일부 차종에서는 고정됩니다. |
| Long Kf(100)x0.01<br>`LongTuningKf` | 목표 가속도를 미리 반영하는 계수입니다. 일부 차종에서는 고정됩니다. |
| LongActuatorDelay(20)x0.01<br>`LongActuatorDelay` | 가감속 명령과 차량이 실제 반응하는 시점 사이의 지연을 보상합니다. |

### 크루즈·차간 → 차간거리

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 갭 단계 수<br>`CruiseGapLevels` | 차간거리 버튼으로 순환할 단계 수를 정합니다. 차량이 지원하는 범위가 적용됩니다. |
| TF(1): 차량간격시간1x0.01s(110)<br>`TFollowGap1` | 차간거리 1단계의 기본 시간 간격입니다. |
| TF(2): 차량간격시간2x0.01s(120)<br>`TFollowGap2` | 차간거리 2단계의 기본 시간 간격입니다. |
| TF(3): 차량간격시간3x0.01s(140)<br>`TFollowGap3` | 차간거리 3단계의 기본 시간 간격입니다. |
| TF(4): 차량간격시간4x0.01s(160)<br>`TFollowGap4` | 차간거리 4단계의 기본 시간 간격입니다. |
| 추종응답성 · 공통<br>`LeadAccelResponse` | 단계별 별도 지정이 없을 때 앞차의 속도 변화에 반응하는 정도입니다. |
| TF1 추종응답성<br>`LeadAccelResponseTF1` | 차간거리 1단계에서 앞차를 따라가는 반응을 따로 정합니다. |
| TF2 추종응답성<br>`LeadAccelResponseTF2` | 차간거리 2단계에서 앞차를 따라가는 반응을 따로 정합니다. |
| TF3 추종응답성<br>`LeadAccelResponseTF3` | 차간거리 3단계에서 앞차를 따라가는 반응을 따로 정합니다. |
| TF4 추종응답성<br>`LeadAccelResponseTF4` | 차간거리 4단계에서 앞차를 따라가는 반응을 따로 정합니다. |
| 차선변경 반응(100%)<br>`DynamicTFollowLC` | 차로변경 중 기존 앞차가 빠져나갔고 거리에 여유가 있을 때 추종 반응을 조정합니다. |
| 속도별 TF 배율<br>`SpeedTFFactor` | 속도가 높아질 때 기본 차간시간에 적용할 배율을 정합니다. |
| 감속 시 차간 여유(0%)<br>`TFollowDecelBoost` | 감속 강도에 따라 앞차와의 목표 간격에 여유를 더합니다. |
| 정차·출발 롱컨 보정<br>`StopGoLongAssist` | 앞차를 따라 멈추고 출발할 때 감속·정지·재출발 중 보정할 단계를 정합니다. |
| 정차·출발 보정: 정차 강도(5)<br>`StopGoStopStrength` | 앞차에 가까워질 때 적용하는 감속과 정지 보정의 강도입니다. |
| 정차·출발 보정: 출발 강도(5)<br>`StopGoStartStrength` | 앞차가 출발할 때 적용하는 가속과 가속도 변화 보정의 강도입니다. |

### 크루즈·차간 → 당근 크루즈

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 크루즈연비제어(2km/h)<br>`CruiseEcoControl` | 하이브리드 차량의 전기 주행 전환을 고려해 목표속도를 일시적으로 조정합니다. |
| 크루즈 코스팅 여유<br>`CruiseCoastingPercent` | 설정속도를 약간 넘었을 때 크루즈의 감속을 완화하는 범위를 정합니다. |
| 당근크루즈감속도x0.01(-1)<br>`CarrotCruiseDecel` | 당근 크루즈의 감속도 설정입니다. |
| 당근크루즈감속도ATCx0.01(-1)<br>`CarrotCruiseAtcDecel` | 자동 회전 보조 중 당근 크루즈에서 적용할 별도 감속도 설정입니다. |

## CCNC 설정

버스전용차로 파란 선 인식(`CcncBlueLaneDisplay`)은 오인식 방지를 위해 비활성화되어 메뉴에서 제외됐습니다. 아래 일곱 항목과 [계기판 표시 조건](Driving.md)을 함께 확인하세요.

### CCNC 계기판·차선·주변차량

| 화면에서 보이는 항목 | 기능 |
|---|---|
| CCNC 계기판 순정형 표시<br>`CcncClusterDisplay` | 지원 차량의 순정 계기판에 주행 보조 상태를 표시합니다. 차선·아이콘의 세부 설정이 따로 있습니다. |
| CCNC 계기판 HDP 파란 핸들 아이콘<br>`CcncHdpIcon` | 크루즈 또는 조향 보조 중 계기판에 나타나는 양손 핸들 아이콘을 표시합니다. |
| CCNC 계기판 신호등 배경<br>`CcncTrafficBackground` | 순정형 계기판의 신호등 배경을 표시할지 정합니다. |
| 차선 색상·점선/실선<br>`CcncLaneMarkingDisplay` | Jetlink가 분류한 일반 차선의 흰색·황색과 실선·점선을 표시합니다. |
| 주황(노란선·사각지대) 차선변경 차단<br>`CcncAutoLaneChangeBlock` | 황색 경계나 사각지대 때문에 주황색으로 표시된 방향의 보조 차로변경을 제한합니다. |
| 옆 차량 표시 (전방레이더)<br>`CcncFrontRadarSide` | 전방 레이더가 추적한 인접 차로 차량을 계기판에 표시합니다. |
| 주변 차량 5슬롯 표시 (HDA1)<br>`CcncHda1MapDisplay` | 지원되는 HDA1 차량에서 전방 한 칸과 좌우 앞뒤 네 칸에 관측한 차량을 배치합니다. |

## 차량·하드웨어

### 현대·기아

| 화면에서 보이는 항목 | 기능 |
|---|---|
| HYUNDAI: CAMERA SCC<br>`HyundaiCameraSCC` | 현대·기아·제네시스의 카메라 기반 크루즈 구성과 속도 제어 연동 방식을 정합니다. |
| HYUNDAI: LDWS ONLY CAR(0)<br>`IsLdwsCar` | 차로이탈 경고만 지원하는 차량의 사양을 구분합니다. |
| 핸들햅틱기능사용(0)<br>`HapticFeedbackWhenSpeedCamera` | 카메라 접근 알림에 핸들 진동이나 계기판·HUD 표시를 사용합니다. |

### 깜박이 제어 → 자동 점등

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 깜박이 자동제어<br>`AutoBlinkerControl` | 자동 방향지시등과 블루투스 원터치 입력을 유지하는 방식을 정합니다. |
| 수동 차선변경 깜박이(시험)<br>`ManualLaneChangeIndicator` | 운전자가 차로를 옮기려는 조향을 확인하고 방향지시등을 요청하는 시험 기능입니다. |
| 수동 턴 자동깜박이(시험)<br>`ManualTurnIndicator` | 운전자의 핸들 조작과 실제 차량 회전을 함께 보고 점등을 요청합니다. |
| 모델 desire 자동깜박이(시험)<br>`ModelDesireIndicator` | 모델이 반복해서 예측한 회전·차로변경 방향을 참고하는 시험 기능입니다. |
| 모델 경로 자동깜박이(시험)<br>`ModelPathIndicator` | 모델의 미래 경로와 조향 방향이 일치하는지 확인해 점등을 요청합니다. |

### 깜박이 제어 → 출력 장치

| 화면에서 보이는 항목 | 기능 |
|---|---|
| Panda/SPAS 깜박이 출력<br>`CanfdBlinkerKick` | 지원 차량에서 요청한 방향지시등을 차량에 전달할 때 Panda와 주차 보조 메시지를 사용합니다. |
| Panda/SPAS 송신 방식<br>`CanfdBlinkerKickMode` | Panda를 통한 방향지시등 요청의 전송 방식을 구분합니다. |
| Panda/SPAS 깜박이: 레버 신호 없는 차 허용(시험)<br>`CanfdBlinkerKickNoLever` | 레버 신호를 수신하지 못하는 구성의 호환성을 확인하는 시험 항목입니다. |
| Panda/SPAS 깜박이: 순정 SPAS 없는 차 허용(시험)<br>`CanfdBlinkerKickNoStock` | 순정 주차 보조 메시지가 없는 구성의 호환성을 확인하는 시험 항목입니다. |
| Panda/SPAS 깜박이 P단 시험<br>`CanfdBlinkerKickTest` | 주차 상태에서 Panda를 통한 방향지시등 응답을 확인하는 진단 항목입니다. |
| CAN-FD SPAS 깜박이 사용(시험)<br>`CanfdBlinkerControl` | 지원하는 CAN-FD 차량의 주차 보조 메시지와 방향지시등 연동을 시험합니다. |
| 정차 SPAS 깜박이 시험<br>`CanfdBlinkerTest` | 정차 중 방향지시등 신호와 차량 응답을 비교하는 진단 항목입니다. |
| 일반 CAN 깜박이 출력(CGW1, 시험)<br>`ClassicCgwBlinker` | 일반 CAN 차량용 방향지시등 출력 시험입니다. CAN-FD 차량은 대상에서 제외됩니다. |
| 일반 CAN 깜박이 P단 시험<br>`ClassicCgwBlinkerTest` | 일반 CAN 차량의 방향지시등 동작을 주차 상태에서 확인하는 시험 항목입니다. |

### 깜박이 제어 → 레버 동작

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 깜빡이 레버로 회전/차선변경 구분 (km/h, 0=끔)<br>`BlinkerLatchedTurn` | 지원하는 현대 CAN-FD 차량에서 레버를 움직인 정도와 속도로 회전과 차로변경을 구분합니다. |
| 원터치 차선변경 요청 5회 대기<br>`LaneChangeLeverWait` | 원터치 신호 직후 차로를 바꿀 수 없는 경우 요청을 유지하는 방식입니다. |

### CANFD·HDA

| 화면에서 보이는 항목 | 기능 |
|---|---|
| CANFD HDA2지원(0)<br>`CanfdHDA2` | 지원 차량에서 고속도로 주행 보조 2 사양을 구분합니다. |
| 계기판 CAN 직접 송신<br>`HyundaiCanfdClusterDirectTx` | 지원하는 카메라 SCC 차량의 계기판 메시지 전달 경로를 정합니다. |
| CANFD 디버그 / 계기판 신호 시험<br>`CanfdDebug` | 계기판 신호와 표시를 점검하는 개발용 기능입니다. 일반 주행 화면과 경고 표시가 달라질 수 있습니다. |
| 계기판 사각지대 카메라 보기<br>`CanfdBvmView` | 지원 차량에서 계기판에 표시할 측면 카메라 방향을 선택합니다. |
| 사각지대 카메라 교대 간격<br>`CanfdBvmAltTime` | 양쪽 카메라를 번갈아 표시할 때 한쪽 영상을 유지하는 시간입니다. |
| 후진 때 사각지대 카메라<br>`CanfdBvmReverse` | 후진 기어에서 표시할 측면 카메라를 선택합니다. 후진을 끝내면 원래 표시로 복귀합니다. |
| HDP 사용(CCNC)<br>`HDPuse` | CCNC에서 HDP 관련 표시를 사용하는 조건을 정합니다. |

### 레이더

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 레이더트랙,SCC레이더설정(0)<br>`EnableRadarTracks` | 앞차 추적에 사용할 레이더와 카메라 정보의 조합을 정합니다. |
| 레이더 좌우 반전<br>`RadarTrackFlip` | 전방 레이더가 보고하는 좌우 위치와 옆 방향 속도를 보정합니다. |
| 코너레이더 사용(0)<br>`EnableCornerRadar` | 지원 차종의 코너 레이더 정보와 끼어드는 차량 감지 기능을 관리합니다. |

### 운전자 모니터링

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 운전자 감시 사용 (예외 설정)<br>`DriverMonitoringEnabled` | 운전자 감시 기능의 사용 상태를 관리합니다. 기본값은 켜짐입니다. |
| 운전자 감시 모드<br>`DriverMonitoringMode` | 운전자 모니터링의 일반 동작과 시험용 동작을 구분합니다. |
| Carrot Vision 사용<br>`CarrotVisionEnabled` | 당근웹으로 도로 영상을 보낼지 정합니다. 운전자 감시와는 별도로 동작합니다. |
| 당근비전 기본 카메라<br>`CarrotVisionCamera` | 당근비전에서 기기 기본값을 따를 때 열리는 카메라를 선택합니다. |
| 도어감지안함<br>`MuteDoor` | 차량 문 열림 감지 처리에 관한 예외 설정입니다. |
| 안전벨트감지안함<br>`MuteSeatbelt` | 안전벨트 상태 감지 처리에 관한 예외 설정입니다. |

### 차량 보조

| 화면에서 보이는 항목 | 기능 |
|---|---|
| MaxAngleFrames(89)<br>`MaxAngleFrames` | 큰 조향각이 이어지는 상황에서 차량별 조향 처리에 사용하는 프레임 수입니다. |
| PCM차량속도제어<br>`SpeedFromPCM` | 순정 크루즈가 속도를 담당하는 차량에서 설정속도와 감속 제어 방식을 정합니다. |

### 기기 하드웨어

| 화면에서 보이는 항목 | 기능 |
|---|---|
| Comma Pedal사용<br>`CommaPedalEnabled` | 지원 차량에서 별도 Comma Pedal 장치로 속도를 제어할 때 쓰는 설정입니다. |
| C3X Lite 하드웨어<br>`HardwareC3xLite` | C3X Lite의 부저, 오디오와 기록 프로세스에 맞춘 전용 옵션입니다. |

## 화면 표시

### 정보 표시

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 디버그정보 표시<br>`ShowDebugUI` | 화면에 진단 정보를 추가로 표시합니다. |
| TPMS정보 표시<br>`ShowTpms` | 타이어 공기압 정보를 표시할 위치입니다. 콤마4에는 적용되지 않습니다. |
| 시간정보표시<br>`ShowDateTime` | 화면에 시각과 날짜 중 어떤 정보를 표시할지 정합니다. |
| 패스끝표시<br>`ShowPathEnd` | 예상 주행 경로의 끝 지점을 표시합니다. |
| 디바이스정보 표시<br>`ShowDeviceState` | 화면에 기기 상태 정보를 표시합니다. |
| 차선정보<br>`ShowLaneInfo` | 주행 경로와 차선, 도로 가장자리 중 어떤 선을 그릴지 선택합니다. |
| 레이더감지정보(0)<br>`ShowRadarInfo` | 레이더 물체와 상대 위치, 정지 차량의 표시 방식을 정합니다. |
| 경로AR표시(0)<br>`ShowRouteInfo` | 지원하는 외부 안내와 연동해 카메라 영상 위에 경로를 겹쳐 표시합니다. |
| 디버그플롯(0)<br>`ShowPlotMode` | 속도·가속도·모델·앞차 등 실시간 그래프로 확인할 값을 선택합니다. |
| 지도 표시(0)<br>`ShowNavMap` | 지원 화면의 오른쪽 Mapbox 패널에 표시할 지도 종류입니다. 당근웹 영역 2는 따로 선택합니다. |

### 경로 표시

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 타이어 궤적<br>`CarrotTireTrajectory` | 타이어 예상 궤적과 차선 사이의 편차를 색과 거리로 보여 줍니다. |
| 패스종류,레인리스(9)<br>`ShowPathMode` | 차선에 고정하지 않고 주행할 때 예상 경로선의 모양입니다. |
| 패스색상,레인리스(12)<br>`ShowPathColor` | 차선에 고정하지 않고 주행할 때 예상 경로선의 색입니다. |
| 패스색상,크루즈OFF(1)<br>`ShowPathColorCruiseOff` | 크루즈가 꺼져 있을 때 사용할 예상 경로선의 색입니다. |
| 패스종류,레인모드(11)<br>`ShowPathModeLane` | 차선 기준 모드의 예상 경로선 모양입니다. |
| 패스색상,레인모드(3)<br>`ShowPathColorLane` | 차선 기준 모드의 예상 경로선 색입니다. |

### 밝기·주행화면

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 주행중 화면밝기(100%)<br>`ShowCustomBrightness` | 주행 중 화면 밝기를 주변 밝기에 맞출지 지정한 비율로 유지할지 선택합니다. |
| 주행화면 구성(C4)<br>`ShowModelView` | 콤마4에서 카메라 영상, 차선, 앞차와 경로를 조합해 표시합니다. |
| 외부 HUD 연결 시 본체 카메라(0)<br>`ShowCameraWithCluster` | 외부 HUD 연결 중 콤마 본체에도 카메라 화면을 표시할지 정합니다. |

### 외부 HUD → 기본

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 외부 HUD 활성화(0)<br>`ClusterHud` | 본체 USB에 연결한 지원 HUD를 관리합니다. Jetson 쪽 USB 연결은 별도입니다. |
| 외부 HUD 밝기(0)<br>`ClusterHudBrightness` | 외부 HUD의 밝기를 자동 또는 지정한 수준으로 조절합니다. |
| 외부 HUD 화면 회전(0)<br>`ClusterHudOrientation` | 지원 HUD의 설치 방향에 맞춰 화면을 회전합니다. |
| 외부 HUD 미러 모드(0)<br>`ClusterHudMirror` | 외부 HUD의 좌우 표시를 반전합니다. |
| 외부 HUD 테마(0)<br>`ClusterHudTheme` | 외부 HUD에 주변 환경에 맞춘 테마, 어두운 테마 또는 밝은 테마를 적용합니다. |
| 클러스터 내비 지도 테마(1)<br>`ClusterNaviMapTheme` | 외부 내비 지도의 밝은 테마와 어두운 테마를 선택합니다. |
| 클러스터 내비 지도 종류(0)<br>`ClusterNaviMapType` | 외부 내비 화면에 일반 지도나 위성 지도를 표시합니다. |
| 클러스터 내비 지도 FPS(1)<br>`ClusterNaviMapFps` | 외부 내비 지도를 초당 몇 번 그릴지 정합니다. HUD 전체 갱신 주기와 별개입니다. |

### 외부 HUD → 화면·카메라

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 외부 HUD 인코더(0)<br>`ClusterHudEncoder` | 외부 HUD 영상을 H.264 또는 JPEG 등으로 인코딩하는 방식입니다. |
| 외부 HUD 화면 모드(0)<br>`ClusterHudScreenMode` | 외부 HUD에 내비·주행 기록·진단 화면 중 어떤 구성을 쓸지 정합니다. |
| 외부 HUD 좌우 배치(0)<br>`ClusterHudPanelLayout` | 외부 HUD의 주행 화면과 정보 영역을 좌우로 배치합니다. |
| 외부 HUD 카메라 뷰 모드(0)<br>`ClusterHudCameraViewMode` | 외부 HUD의 일반 전방·광각 영상과 속도에 따른 화면 전환을 선택합니다. |

### 외부 HUD → 레이더 표시

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 외부 HUD 레이더 정보 표시(4)<br>`ClusterHudRadarInfo` | 레이더 물체에 속도와 거리를 어디까지 표시할지 정합니다. |
| 외부 HUD 레이더 표시 옵션(0)<br>`ClusterHudRadarDisplay` | 서로 가까운 레이더 감지점을 묶어 표시할지 개별로 표시할지 정합니다. |
| 외부 HUD 레이더 소스 색구분(0)<br>`ClusterHudRadarSourceColor` | 레이더와 주행 보조 시스템 등 물체의 정보 출처에 따라 색을 구분합니다. |

### 외부 HUD → 성능·디버그

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 외부 HUD 디버깅(0)<br>`ClusterHudDebug` | 외부 HUD가 동작할 조건과 추가로 표시할 진단 정보를 선택합니다. |

## 시스템

### 녹화·전원

| 화면에서 보이는 항목 | 기능 |
|---|---|
| RoadCam녹화<br>`RecordRoadCam` | 전방 영상만 녹화할지 광각 영상까지 녹화할지 정합니다. 기록하지 않은 영상은 나중에 다운로드할 수 없습니다. |
| 자동전원OFF(분)<br>`MaxTimeOffroadMin` | 시동이 꺼진 뒤 콤마가 전원을 끄기까지 대기하는 시간입니다. |

### 카메라

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 광각 전방 카메라 사용<br>`UseWideCamera` | 광각 카메라 입력을 사용할지 정합니다. 영상 녹화 범위는 따로 설정합니다. |

### 네트워크·지도

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 부팅시 핫스팟켜기<br>`HotspotOnBoot` | 지원하는 통신 환경에서 기기가 시작될 때 핫스팟을 켭니다. |
| 맵박스 스타일<br>`MapboxStyle` | Mapbox의 기본·어두운 배경·위성 지도 스타일을 선택합니다. |

### 사운드

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 사운드 언어<br>`SoundLanguageSetting` | 안내 음성의 언어를 선택합니다. 자동 설정은 기기 언어를 따릅니다. |
| 사운드볼륨조절(100%)<br>`SoundVolumeAdjust` | 일반 안내음의 크기를 조정합니다. 운전자 감시 경고음에는 별도의 하한이 있습니다. |
| 사운드볼륨조절, 인게이지 볼륨(10%)<br>`SoundVolumeAdjustEngage` | 주행 보조가 켜질 때 들리는 안내음의 크기를 조정합니다. |

### 소프트웨어

| 화면에서 보이는 항목 | 기능 |
|---|---|
| 소프트웨어메뉴활성화<br>`SoftwareMenu` | 기기 소프트웨어 메뉴와 업데이트 프로세스를 관리합니다. 당근웹 자동 업데이트와 별도입니다. |
