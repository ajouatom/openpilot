import { mappingButtons, gestureToken, splitGesture, learnEvents, REMOTE_ACTIONS, gestureOptions } from "./bluetooth_mapping.js";
import { AUDIO_SINK, carDevices } from "./bluetooth_car.js";

const WORDS = {
  ko: {
    obdHowTitle: "OBD2 동글 연결 순서",
    obdSteps: "OBD 포트에 블루투스 ELM327 동글을 꽂습니다. 폰 앱은 끄세요(동글은 한 기기에만 붙습니다).\nJoongyu Lab > 기기 > OBD 동글(BLE) 수집·타이어 표시를 켭니다.\n정차·크루즈 해제 상태에서 ‘장치 검색 (30초)’을 누릅니다.\n내 동글을 찾아 ‘OBD2 동글로 사용’을 누릅니다. 페어링은 필요 없습니다.\n폰에서 PIN(보통 1234)을 넣고 쓰던 동글이면 ‘OBD2 동글로 사용 (PIN 페어링)’을 눌러 PIN을 넣습니다.\n주행 중 1분 안에 화면 오른쪽 검은 칸에 타이어 압력·온도가 나오면 끝입니다. 진단기는 도구 > OBD 진단기에 있습니다.\n동글을 그만 쓰려면 ‘사용 안 함’, 바꾸려면 ‘삭제’를 누르고 새로 고릅니다.",
    remoteHow: "블루투스 리모컨: ‘블루투스 리모컨으로 사용’을 누르면 페어링 후 리모컨 설정이 열립니다.",
    obdUse: "OBD2 동글로 사용", obdPinUse: "OBD2 동글로 사용 (PIN 페어링)", obdTag: "OBD2 동글", obdNone: "OBD2 동글: 선택 안 됨", obdOff: "사용 안 함", remoteUse: "블루투스 리모컨으로 사용", remoteSettings: "리모컨 설정",
    forgetConfirm: "이 장치의 저장된 연결 정보(페어링, 리모컨 매핑, OBD2 동글 지정)를 지웁니다. 장치는 다시 검색하면 목록에 나오고, 새로 고를 수 있습니다.", obdHint: "ELM327 추정 (FFF0)",
    carTitle: "차 블루투스 연결", carHowTitle: "차 연결 순서",
    carSteps: "차 화면에서 블루투스 ‘새 기기 추가’를 켭니다.\n여기서 ‘장치 검색 (30초)’을 누릅니다.\n내 차를 찾아 ‘차 스피커로 사용’을 누릅니다.\n차와 여기에 같은 번호가 나오면 양쪽에서 확인하고, 차 오디오를 블루투스로 바꿉니다.",
    carSearch: "차를 찾는 동안 OBD 동글이 쉽니다.", carPreparing: "블루투스 준비 중…",
    carCaution: "차 스피커를 쓰는 동안 OBD 동글은 쉬고, 폰 음악은 끊길 수 있음.",
    carUse: "차 스피커로 사용", carTag: "차 스피커", carNone: "차 스피커: 선택 안 됨", carHint: "오디오 장치",
    carForgetConfirm: "이 차의 저장된 연결 정보(페어링, 차 스피커 지정)를 지웁니다. 다시 검색하면 목록에 나오고, 새로 고를 수 있습니다.",
    fwCurrent: "펌웨어 최신", fwUpdating: "펌웨어 업데이트 중", fwVerify: "업데이트 확인 대기",
    b1Register: "B1 자동 연결 등록", b1Forget: "B1 자동 연결 해제",
    blinkerLeft: "왼쪽 방향지시등 켜기", blinkerRight: "오른쪽 방향지시등 켜기",
    bvmLeft: "왼쪽 사각지대 화면(BVM) 켜기/끄기", bvmRight: "오른쪽 사각지대 화면(BVM) 켜기/끄기",
    blinkRequested: "방향지시등 요청 전달",
    doubleEnabled: "더블클릭 사용", longEnabled: "길게 누르기 사용",
    fastHelp: "두 옵션을 끄면 키 버튼은 누르는 즉시 한 번 실행합니다. 터치 방향은 판별되는 즉시 실행하며, 터치 탭은 뗄 때 실행합니다. 꺼둔 동작의 매핑은 보존됩니다.",
    blinkHelp: "지원하는 젯슨 USB-CAN/B1 차량에서 실제 방향지시등을 조작합니다. 반대 방향을 빠르게 누르면 현재 점멸 종료 후 가장 최근 요청을 실행합니다(대기 최대 3.2초). 깜박이 자동제어 1·2에서는 5km/h 이하에서 켠 신호를 회전 완료까지 유지하며 같은 버튼으로 취소합니다. 순정 레버가 우선합니다. 실제 깜박이 입력에 기존 차로변경 설정이 반응할 수 있습니다.",
    title: "블루투스 연결", close: "닫기", scan: "장치 검색 (30초)", on: "블루투스 켜기", off: "블루투스 끄기",
    help: "정차하고 크루즈를 해제한 상태에서 설정하세요. 매핑을 켜면 해당 장치의 원래 터치·키보드·볼륨 입력을 차단합니다. 차로변경은 기존 속도·측후방·조향 조건을 따릅니다. 휴대폰도 페어링할 수 있지만 통화·오디오·네트워크 기능은 제공하지 않습니다.",
    empty: "장치를 페어링 모드로 놓고 검색하세요. 기존 휴대폰에 연결되어 있다면 그 연결을 해제하세요.",
    pair: "페어링", connect: "연결", disconnect: "연결 해제", forget: "삭제", paired: "페어링됨", connected: "연결됨",
    profile: "입력 종류", generic: "일반 키보드 / HID", enabled: "캐럿 매핑 사용 (원래 HID 입력 차단)",
    save: "매핑 저장", saved: "저장했습니다", test: "키 등록 / 시험 시작 (120초)", stop: "시험 종료", waiting: "시험 준비 중…",
    testing: "시험 중: 차량 명령은 보내지 않습니다. 버튼을 누르면 아래에 표시됩니다. 새 키는 자동으로 목록에 추가됩니다.",
    idle: "입력 대기", blocked: "정차·크루즈 해제 상태 또는 입력 서비스가 확인되지 않아 설정할 수 없습니다.",
    grabbed: "HID 입력 독점 중", inactive: "입력 독점 대기 (연결·매핑 사용 여부 확인)", learnHelp: "먼저 입력 종류와 매핑을 저장한 뒤 시험을 시작하세요. 일반 HID는 시험 중 버튼을 눌렀다 떼어 등록합니다. 변경한 기능은 다시 저장해야 적용됩니다. Yiser-J6의 길게 누르기 지원 여부는 리모컨이 보내는 실제 입력에 따라 다릅니다.",
    none: "사용 안 함", accelCruise: "크루즈 + (accelCruise)", decelCruise: "크루즈 − (decelCruise)",
    laneLeft: "왼쪽 차로변경", laneRight: "오른쪽 차로변경", paddleDecel: "패들 감속", gapAdjustCruise: "크루즈 갭",
    up: "위", down: "아래", left: "왼쪽", right: "오른쪽", center: "중앙", "1": "1", "2": "2",
    cancel: "취소", confirm: "확인", pin: "PIN / 패스키", prompt: "페어링 확인", display: "상대 장치에 표시된 번호를 입력하거나 아래 번호를 확인하세요.",
    scanning: "검색 중", ready: "준비", unavailable: "블루투스 어댑터를 사용할 수 없습니다", noService: "입력 서비스가 실행되지 않았습니다",
    unsaved: "변경 내용을 저장하세요", sent: "차량 명령 전달", testEvent: "시험 입력", ignored: "명령 미전달", battery: "배터리",
    single: "짧게 누르기", double: "더블클릭", long: "길게 누르기", carrotCruise: "CarrotCruise (가속 제한 진입)",
    gestures: "더블클릭은 두 번의 뗌 간격이 350ms 이내일 때 인식합니다. 더블클릭을 지정한 키는 짧게 누르기도 350ms 기다립니다. ‘길게 누르기’에 기능을 지정하면 누른 채 700ms 후 실행합니다. 크루즈 +/−(10단위 동작 포함)는 이후 500ms 간격으로 반복하고, 나머지 기능은 한 번만 실행합니다. 버튼을 떼거나 연결이 끊기면 반복을 멈춥니다. 페달·핸들 버튼 조작, 크루즈 해제 또는 10초 경과 후에는 떼었다 다시 눌러야 합니다. 누름 시간을 보내지 않는 리모컨은 길게 누르기를 구분할 수 없습니다. 시험 중에는 모든 키에서 세 동작을 구분합니다.",
    multi: "여러 장치를 함께 사용할 수 있으며 장치별로 매핑을 저장합니다 (최대 16개 등록, 실제 동시 연결 수는 기기에 따라 다름). 입력은 순서대로 처리하며 400ms 지난 명령은 버립니다. 키 등록 시험은 선택한 한 장치에만 적용됩니다. 다른 활성 장치는 계속 동작합니다.",
    carrotHelp: "CarrotCruise는 기존 가속 제한 모드에 진입합니다. 다시 눌러도 해제되지 않으며 크루즈 +로 해제합니다. 실제 가속 제한은 해당 차종의 기존 지원과 CarrotCruiseDecel 설정을 따릅니다.",
    mappingOn: "매핑 켜짐", mappingOff: "매핑 꺼짐", receiving: "입력 수신 중",
    accelCruiseLong: "크루즈 + 길게 (10단위 조절)", decelCruiseLong: "크루즈 − 길게 (10단위 조절)",
    gapAdjustCruiseLong: "갭 길게 (주행 모드 순환)", lfaButton: "LFA 버튼", lfaButtonLong: "LFA 길게 (차선 모드 전환)",
    cancelCruise: "크루즈 취소", cancelLong: "취소 길게 (크루즈·조향 해제)",
    buttonHelp: "크루즈 +/−는 크루즈가 꺼져 있으면 기존 활성화 조건을 거쳐 켜기를 요청합니다. 버튼의 ‘길게’ 동작도 기능 목록에서 선택할 수 있습니다. 예: 리모컨 짧게 누르기 → 크루즈 + 길게. 이 경우 추가로 기다리지 않고 핸들 버튼의 롱 동작을 한 번 실행합니다. LFA와 갭의 동작은 기존 설정을 따릅니다.",
    b1State_idle: "대기", b1State_connecting: "연결 중", b1State_ready: "준비됨", b1State_sending: "전송 중",
    b1State_waiting: "응답 대기", b1State_driver_override: "운전자 조작 우선", b1State_error: "오류", b1State_missing: "미연결",
    keyPrefix: "키", swipePrefix: "스와이프", tapPrefix: "터치",
  },
  en: {
    obdHowTitle: "Connecting the OBD2 dongle",
    obdSteps: "Plug a Bluetooth ELM327 dongle into the OBD port. Close the phone app (the dongle accepts one device at a time).\nTurn on Joongyu Lab > Device > OBD dongle (BLE).\nStationary with cruise off, press ‘Scan devices (30s)’.\nFind your dongle and press ‘Use as OBD2 dongle’. No pairing is needed.\nA dongle that asked your phone for a PIN (usually 1234): press ‘Use as OBD2 dongle (PIN pairing)’ and enter the PIN.\nWhile driving, within a minute the tire pressure and temperature appear in the black column on the right of the screen. The diagnostic tool is under Tools > OBD diagnostics.\nTo stop using the dongle press ‘Not used’; to change dongles press ‘Delete’ and choose the new one.",
    remoteHow: "Bluetooth remote: press ‘Use as Bluetooth remote’; after pairing, the remote settings open.",
    obdUse: "Use as OBD2 dongle", obdPinUse: "Use as OBD2 dongle (PIN pairing)", obdTag: "OBD2 dongle", obdNone: "OBD2 dongle: none selected", obdOff: "Not used", remoteUse: "Use as Bluetooth remote", remoteSettings: "Remote settings",
    forgetConfirm: "Delete this device's saved connection (pairing, remote mapping, OBD2 dongle choice)? It shows up again when you scan, and you can choose it again.", obdHint: "likely ELM327 (FFF0)",
    carTitle: "Connect the car", carHowTitle: "Connecting the car",
    carSteps: "On the car screen, open Bluetooth and choose ‘Add new device’.\nPress ‘Scan devices (30s)’ here.\nFind your car and press ‘Use as car speaker’.\nWhen the car and this page show the same number, confirm on both, then switch the car audio to Bluetooth.",
    carSearch: "The OBD dongle rests while the car is being looked for.", carPreparing: "Preparing Bluetooth…",
    carCaution: "While the car speaker is in use the OBD dongle rests, and phone music may stop.",
    carUse: "Use as car speaker", carTag: "Car speaker", carNone: "Car speaker: none selected", carHint: "audio device",
    carForgetConfirm: "Delete this car's saved connection (pairing, car speaker choice)? It shows up again when you scan, and you can choose it again.",
    fwCurrent: "Firmware current", fwUpdating: "Updating firmware", fwVerify: "Awaiting firmware verification",
    b1Register: "Register B1 auto-connect", b1Forget: "Remove B1 auto-connect",
    blinkerLeft: "Turn on left indicator", blinkerRight: "Turn on right indicator",
    bvmLeft: "Left blind-spot view (BVM) on/off", bvmRight: "Right blind-spot view (BVM) on/off",
    blinkRequested: "Indicator request forwarded",
    doubleEnabled: "Enable double click", longEnabled: "Enable long press",
    fastHelp: "With both options off, keys fire once on press. Touch directions fire when identified; touch taps fire on release. Disabled gesture mappings are preserved.",
    blinkHelp: "Controls physical indicators on supported Jetson USB-CAN/B1 vehicles. Rapid opposite inputs keep the latest request until the current sequence ends (up to 3.2 seconds). Automatic turn signals mode 1/2 holds signals started at or below 5 km/h until turn completion; the same button cancels. The stock lever has priority. Existing lane-change settings may react to the actual indicators.",
    title: "Bluetooth connections", close: "Close", scan: "Scan devices (30s)", on: "Enable Bluetooth", off: "Disable Bluetooth",
    help: "Configure while stationary with cruise disengaged. Enabling a mapping captures this device's original touch, keyboard and volume input. Lane changes retain existing speed, blind-spot and steering conditions. Phones can pair; calls, audio and networking are not provided.",
    empty: "Put your device in pairing mode and scan. Disconnect it from its previous phone if needed.",
    pair: "Pair", connect: "Connect", disconnect: "Disconnect", forget: "Forget", paired: "Paired", connected: "Connected",
    profile: "Input profile", generic: "Generic keyboard / HID", enabled: "Use Carrot mapping (capture original HID input)",
    save: "Save mapping", saved: "Saved", test: "Learn / test keys (120s)", stop: "End test", waiting: "Preparing test…",
    testing: "Test mode: no vehicle commands. Press and release a button to see it below. New keys are added to the list automatically.",
    idle: "Waiting for input", blocked: "Setup requires a fresh stationary, disengaged state and the input service.",
    grabbed: "Exclusive HID capture active", inactive: "Waiting for HID capture (check connection and mapping)",
    learnHelp: "Save the input profile and mapping before testing. Press and release each generic HID button during the test to learn it. Save again to apply edited actions. Long-press support on Yiser-J6 depends on the events reported by the remote.",
    none: "No action", accelCruise: "Cruise + (accelCruise)", decelCruise: "Cruise − (decelCruise)", laneLeft: "Lane change left", laneRight: "Lane change right",
    paddleDecel: "Paddle deceleration", gapAdjustCruise: "Cruise gap", up: "Up", down: "Down", left: "Left", right: "Right", center: "Center", "1": "1", "2": "2",
    cancel: "Cancel", confirm: "Confirm", pin: "PIN / passkey", prompt: "Pairing confirmation", display: "Enter the code shown on the other device, or verify the code below.",
    scanning: "Scanning", ready: "Ready", unavailable: "Bluetooth adapter unavailable", noService: "Input service is not running",
    unsaved: "Save your changes", sent: "Vehicle command sent", testEvent: "Test input", ignored: "Command not sent", battery: "Battery",
    single: "Short press", double: "Double click", long: "Long press", carrotCruise: "CarrotCruise (enter acceleration limit)",
    gestures: "Double clicks require releases within 350ms. Assigning a double click delays the short press by 350ms. An assigned Long press fires after holding for 700ms. Cruise +/− (including 10-step actions) then repeat every 500ms; other actions fire once. Release or disconnection stops repetition. After a pedal or steering-wheel button input, cruise disengagement, or 10 seconds, release and press again. Remotes that do not report hold duration cannot distinguish long presses. Test mode recognizes all three gestures on every key.",
    multi: "Use multiple devices with separate mappings (up to 16 saved; simultaneous connections depend on hardware). Commands are processed in order and expire after 400ms. Learning tests only the selected device; other enabled devices continue operating.",
    carrotHelp: "CarrotCruise enters the existing acceleration-limiting mode. Repeating it keeps the mode on; Cruise + exits it. Actual limiting follows existing vehicle support and CarrotCruiseDecel.",
    mappingOn: "Mapping on", mappingOff: "Mapping off", receiving: "Receiving input",
    accelCruiseLong: "Cruise + long (10-step adjustment)", decelCruiseLong: "Cruise − long (10-step adjustment)",
    gapAdjustCruiseLong: "Gap long (cycle driving mode)", lfaButton: "LFA button", lfaButtonLong: "LFA long (toggle lane-line mode)",
    cancelCruise: "Cancel cruise", cancelLong: "Cancel long (cruise and lateral off)",
    buttonHelp: "Cruise +/− request engagement through existing checks when cruise is off. Native long-button actions are separate choices: for example, a short remote press can run Cruise + long once, with no additional hold delay. LFA and gap actions follow existing settings.",
    b1State_idle: "Idle", b1State_connecting: "Connecting", b1State_ready: "Ready", b1State_sending: "Sending",
    b1State_waiting: "Waiting", b1State_driver_override: "Driver override", b1State_error: "Error", b1State_missing: "Missing",
    keyPrefix: "Key", swipePrefix: "Swipe", tapPrefix: "Tap",
  },
  zh: {
    obdHowTitle: "OBD2 适配器连接步骤",
    obdSteps: "将蓝牙 ELM327 适配器插入 OBD 接口，并关闭手机 App（适配器同时只能连接一台设备）。\n开启 Joongyu Lab > 设备 > OBD 适配器(BLE)。\n在停车且退出巡航的状态下点击“扫描设备 (30秒)”。\n找到你的适配器并点击“用作 OBD2 适配器”，无需配对。\n手机连接时要求输入 PIN（通常为 1234）的适配器：点击“用作 OBD2 适配器 (PIN 配对)”并输入 PIN。\n行驶中一分钟内屏幕右侧黑色栏显示胎压和温度即完成。诊断工具在 工具 > OBD 诊断。\n停止使用适配器点击“不使用”，更换适配器时点击“删除”后重新选择。",
    remoteHow: "蓝牙遥控器：点击“用作蓝牙遥控器”，配对完成后会打开遥控器设置。",
    obdUse: "用作 OBD2 适配器", obdPinUse: "用作 OBD2 适配器 (PIN 配对)", obdTag: "OBD2 适配器", obdNone: "OBD2 适配器: 未选择", obdOff: "不使用", remoteUse: "用作蓝牙遥控器", remoteSettings: "遥控器设置",
    forgetConfirm: "删除该设备保存的连接信息（配对、遥控映射、OBD2 适配器选择）？重新扫描后仍会显示，可以重新选择。", obdHint: "疑似 ELM327 (FFF0)",
    carTitle: "连接车载蓝牙", carHowTitle: "车辆连接步骤",
    carSteps: "在车机屏幕的蓝牙中选择“添加新设备”。\n在这里点击“扫描设备 (30秒)”。\n找到您的车并点击“用作车载扬声器”。\n车机与此处显示相同数字时，两边都确认，然后将车内音频切换为蓝牙。",
    carSearch: "查找车辆期间 OBD 适配器会暂停。", carPreparing: "正在准备蓝牙…",
    carCaution: "使用车载扬声器期间 OBD 适配器会暂停，手机音乐可能中断。",
    carUse: "用作车载扬声器", carTag: "车载扬声器", carNone: "车载扬声器: 未选择", carHint: "音频设备",
    carForgetConfirm: "删除这辆车保存的连接信息（配对、车载扬声器选择）？重新扫描后仍会显示，可以重新选择。",
    fwCurrent: "固件已是最新", fwUpdating: "正在更新固件", fwVerify: "等待验证固件",
    b1Register: "注册 B1 自动连接", b1Forget: "取消 B1 自动连接",
    blinkerLeft: "开启左转向灯", blinkerRight: "开启右转向灯",
    blinkRequested: "已转发转向灯请求",
    doubleEnabled: "启用双击", longEnabled: "启用长按",
    fastHelp: "关闭这两个选项时，按键在按下时立即触发一次；触摸方向在识别后立即触发，轻触点击在松开时触发。已关闭手势的映射配置会保留。",
    blinkHelp: "在支持的 Jetson USB-CAN/B1 车辆上控制物理转向灯。快速按反方向会在当前闪烁结束后执行最新请求（最多等待 3.2 秒）。自动转向灯模式 1/2 在 5 km/h 以下开启的信号会保持到转弯完成，再按同侧按钮取消。原车拨杆优先。实际转向灯输入可能会触发已有变道设置。",
    title: "蓝牙连接", close: "关闭", scan: "扫描设备 (30秒)", on: "开启蓝牙", off: "关闭蓝牙",
    help: "请在停车且退出巡航的状态下进行配置。启用映射会接管该设备原有的触摸、键盘和音量输入。变道仍遵循现有车速、盲区和转向条件。手机也可配对，但不提供通话、音频或网络功能。",
    empty: "请将设备置于配对模式后开始扫描。若已连接其他手机，请先断开。",
    pair: "配对", connect: "连接", disconnect: "断开连接", forget: "删除", paired: "已配对", connected: "已连接",
    profile: "输入类型", generic: "通用键盘 / HID", enabled: "启用 Carrot 映射（接管原 HID 输入）",
    save: "保存映射", saved: "已保存", test: "按键学习 / 测试 (120秒)", stop: "结束测试", waiting: "正在准备测试…",
    testing: "测试中：不会发送控车指令。按下并松开按钮即可在下方显示，新按键会自动加入列表。",
    idle: "等待输入", blocked: "需要处于静止、未接管状态且输入服务已运行才能设置。",
    grabbed: "已独占接管 HID 输入", inactive: "等待接管 HID（请检查连接状态与是否启用映射）",
    learnHelp: "请先保存输入类型和映射配置，再开始测试。通用 HID 在测试期间按下并松开按键即可学习。修改功能后需再次保存生效。Yiser-J6 是否支持长按取决于遥控器实际发送的事件。",
    none: "不使用", accelCruise: "巡航 + (accelCruise)", decelCruise: "巡航 − (decelCruise)",
    laneLeft: "向左变道", laneRight: "向右变道", paddleDecel: "拨片减速", gapAdjustCruise: "跟车时距",
    up: "上", down: "下", left: "左", right: "右", center: "中键", "1": "1", "2": "2",
    cancel: "取消", confirm: "确认", pin: "PIN / 配对码", prompt: "配对确认", display: "请输入对方设备上显示的配对码，或核对下方数字。",
    scanning: "正在扫描", ready: "就绪", unavailable: "蓝牙适配器不可用", noService: "输入服务未运行",
    unsaved: "请先保存更改", sent: "已发送控车指令", testEvent: "测试输入", ignored: "未发送指令", battery: "电量",
    single: "短按", double: "双击", long: "长按", carrotCruise: "CarrotCruise（进入加速限制）",
    gestures: "两次松开间隔在 350ms 内识别为双击。若为按键指定了双击，短按也会延迟 350ms 触发。指定“长按”后需按住 700ms 触发；巡航 +/−（含 10 单位调节）随后每 500ms 重复一次，其余功能仅触发一次。松开按键或断开连接会停止重复。踩踏板、操作方向盘按键、退出巡航或超过 10 秒后需松开重按。不上报按住时长的遥控器无法区分长按。测试模式下所有按键均会区分三种手势。",
    multi: "可同时使用多个设备并分别保存映射（最多保存 16 个，实际并发连接数取决于硬件）。指令按顺序处理，超过 400ms 的指令会被丢弃。按键学习仅针对当前选中的设备，其他已启用设备继续正常工作。",
    carrotHelp: "CarrotCruise 会进入现有加速限制模式。再次按下不会退出，需按巡航 + 退出。实际加速限制遵循车辆支持及 CarrotCruiseDecel 设置。",
    mappingOn: "映射已开启", mappingOff: "映射已关闭", receiving: "正在接收输入",
    accelCruiseLong: "巡航 + 长按（10 单位调节）", decelCruiseLong: "巡航 − 长按（10 单位调节）",
    gapAdjustCruiseLong: "时距长按（切换驾驶模式）", lfaButton: "LFA 按键", lfaButtonLong: "LFA 长按（切换车道线模式）",
    cancelCruise: "取消巡航", cancelLong: "长按取消（退出巡航与横向控制）",
    buttonHelp: "巡航关闭时按巡航 +/− 会通过现有条件请求激活。原车按键的“长按”动作可单独选择，例如遥控器短按直接执行一次“巡航 + 长按”，无需额外长按等待。LFA 和时距动作遵循现有设置。",
    b1State_idle: "空闲", b1State_connecting: "连接中", b1State_ready: "就绪", b1State_sending: "发送中",
    b1State_waiting: "等待响应", b1State_driver_override: "驾驶员接管优先", b1State_error: "错误", b1State_missing: "未连接",
    keyPrefix: "按键", swipePrefix: "滑动", tapPrefix: "点击",
  },
};
const OBD_SERVICE = "0000fff0-0000-1000-8000-00805f9b34fb";  // ELM327 BLE GATT service (hint only; the user picks the dongle)
const SPP_SERVICE = "00001101-0000-1000-8000-00805f9b34fb";  // classic serial port: a paired PIN dongle (obdd link.rs SPP_UUID)
const DEFAULTS = { up: "accelCruise", down: "decelCruise", left: "laneLeft", right: "laneRight", center: "paddleDecel", "1": "gapAdjustCruise", "2": "none" };
const ACTIONS = REMOTE_ACTIONS;
let dialog, state, selected, draft, timer, devicesSignature, busy = false, promptId, dirty = false, openAfterPair = null, pickAfterPair = null, carMode = false, preparing = false;
const t = (key) => WORDS[typeof LANG !== "undefined" && (LANG === "ko" || LANG === "zh") ? LANG : "en"][key] || key;
const actionLabel = (action) => t(action === "cancel" ? "cancelCruise" : action);
const buttonLabel = (base) => {
  if (base.startsWith("key:")) return `${t("keyPrefix")} ${base.slice(4)}`;
  if (base.startsWith("swipe:")) return `${t("swipePrefix")} ${base.slice(6).toUpperCase()}`;
  if (base.startsWith("tap:")) return `${t("tapPrefix")} (${base.slice(4).replace(":", ", ")})`;
  return t(base);
};
const tokenLabel = (token) => { const [base, gesture] = splitGesture(token); return `${buttonLabel(base)} · ${t(gesture)}`; };
const b1StateLabel = (value) => {
  if (!value) return "";
  const [state, ...details] = value.split(" · ");
  const key = `b1State_${state}`, label = t(key);
  return [label === key ? state : label, ...details].join(" · ");
};
let seenEvents = new Set();
const element = (tag, text, className) => { const e = document.createElement(tag); if (text != null) e.textContent = text; if (className) e.className = className; return e; };
const part = (id) => dialog.querySelector(`[data-bt="${id}"]`);
const region = (id, tag = "div") => { const e = element(tag); e.dataset.bt = id; return e; };
function howTo(use, ...after) {  // in-app steps: the OBD2 dongle with the one-line remote hint, or the car
  const box = element("div"), list = element("ol");
  for (const line of t(`${use}Steps`).split("\n")) list.append(element("li", line));
  const title = element("p"); title.append(element("strong", t(`${use}HowTitle`)));
  box.append(title, list, ...after.map((line) => element("p", t(line))));
  return box;
}
// appConfirm shows the page-level #appDialog, but this showModal() <dialog> sits in the top layer and would cover it
// (seen on the device 12-09: the confirm stayed hidden behind and the buttons stayed locked). Show it inside for the call.
async function confirmHere(message, title) {
  const box = document.getElementById("appDialog"), home = box?.parentNode, next = box?.nextSibling;
  if (box && dialog?.open) dialog.append(box);
  try { return await appConfirm(message, { title }); }
  finally { if (box && home && box.parentNode !== home) home.insertBefore(box, next); }
}
function button(label, action, mutation = true) {
  const e = element("button", t(label), "btn"); e.type = "button";
  if (mutation) e.dataset.mutation = "true";
  e.onclick = mutation ? () => run(action) : action; return e;
}
async function api(operation, data, base = "/api/bluetooth") {
  const response = await fetch(`${base}${operation ? `/${operation}` : ""}`, operation ? {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data || {}),
  } : { cache: "no-store" });
  if (!response.ok) throw new Error(await response.text());
  return response.json();
}
// A BLE dongle keeps the radio's BR/EDR off, and a car has nothing else: the OBD daemon rests until searchEnd, the pick or
// two minutes. The server answers once the radio is ready.
async function searchCar() {
  preparing = true;
  try { await api("search", {}, "/api/virtual-shift"); } finally { preparing = false; }
}
const searchEnd = () => api("search-end", {}, "/api/virtual-shift").catch(() => {});
async function run(action) {
  if (busy) return;
  busy = true; lock(); part("error").textContent = "";
  try { await action(); await refresh(); } catch (error) { part("error").textContent = error.message; }
  finally { busy = false; lock(); }
}
function lock() {
  dialog?.querySelectorAll('[data-mutation="true"]').forEach(e => { e.disabled = busy || !state?.runtime?.stationary || e.dataset.gestureDisabled === "true"; });
}
function selectDevice(device) {
  if (dirty) { part("error").textContent = t("unsaved"); return; }
  selected = device.address;
  const stored = state.config.devices[selected];
  draft = stored ? structuredClone(stored) : { name: device.name, profile: /yiser-j6/i.test(device.name) ? "yiser-j6" : "generic", enabled: false, mapping: {}, gestures: { double: false, long: false } };
  if (!stored && draft.profile === "yiser-j6") draft.mapping = { ...DEFAULTS };
  draft.gestures = { ...gestureOptions(draft) };
  dirty = false;
  seenEvents = new Set((state.runtime.recent_events || []).map(e => e.id)); renderEditor();
}
function renderEditor() {
  const editor = part("editor"); editor.replaceChildren(); if (!draft) return;
  editor.append(element("h3", `${draft.name || selected} · ${selected}`));
  const label = element("label", t("profile")), select = element("select");
  for (const [value, text] of [["yiser-j6", "Yiser-J6"], ["generic", t("generic")]]) { const option = element("option", text); option.value = value; select.append(option); }
  select.value = draft.profile; select.dataset.mutation = "true";
  select.onchange = () => { draft.profile = select.value; draft.mapping = select.value === "yiser-j6" ? { ...DEFAULTS } : {}; dirty = true; renderEditor(); };
  label.append(select); editor.append(label);
  const enabledLabel = element("label"), enabled = element("input"); enabled.type = "checkbox"; enabled.checked = draft.enabled; enabled.dataset.mutation = "true";
  enabled.onchange = () => { draft.enabled = enabled.checked; dirty = true; }; enabledLabel.append(enabled, document.createTextNode(t("enabled"))); editor.append(enabledLabel);
  for (const kind of ["double", "long"]) {
    const label = element("label"), toggle = element("input");
    toggle.type = "checkbox"; toggle.checked = draft.gestures[kind]; toggle.dataset.mutation = "true";
    toggle.onchange = () => { draft.gestures[kind] = toggle.checked; dirty = true; renderMappings(); };
    label.append(toggle, document.createTextNode(t(`${kind}Enabled`))); editor.append(label);
  }
  editor.append(element("p", t("fastHelp")), element("p", t("blinkHelp")));
  const rows = region("mapping"); editor.append(rows); renderMappings();
  const actions = element("div", null, "bt-actions");
  actions.append(button("save", async () => {
    await api("device-config", { address: selected, device: draft });
    dirty = false; part("notice").textContent = t("saved");
  }), button("test", async () => {
    if (dirty || !state.config.devices[selected]) throw new Error(t("unsaved"));
    seenEvents = new Set((state.runtime.recent_events || []).map(e => e.id));
    await api("learn", { address: selected, enabled: true }); part("notice").textContent = t("waiting");
  }), button("stop", async () => { await api("learn", { address: selected, enabled: false }); }));
  editor.append(actions, element("p", t("learnHelp")), element("p", t("gestures")), element("p", t("buttonHelp")), element("p", t("carrotHelp")), region("notice"), region("capture"), region("event", "output")); lock();
}
function renderMappings() {
  const rows = part("mapping"); rows.replaceChildren();
  for (const base of mappingButtons(draft.mapping)) {
    const row = element("fieldset", null, "bt-mapping-row"); row.append(element("legend", buttonLabel(base)));
    for (const gesture of ["single", "double", "long"]) {
      const token = gestureToken(base, gesture), label = element("label", t(gesture)), select = element("select"); select.dataset.mutation = "true";
      select.dataset.gestureDisabled = String(gesture !== "single" && !draft.gestures[gesture]);
      select.setAttribute("aria-label", tokenLabel(token));
      for (const value of ACTIONS) { const option = element("option", actionLabel(value)); option.value = value; select.append(option); }
      select.value = draft.mapping[token] || "none"; select.onchange = () => { draft.mapping[token] = select.value; dirty = true; };
      label.append(select); row.append(label);
    }
    rows.append(row);
  }
  lock();
}
function renderDevices() {
  const devices = carMode ? carDevices(state.devices)
    : [...state.devices].sort((a, b) => Number(b.paired) - Number(a.paired) || a.address.localeCompare(b.address));
  const signature = JSON.stringify(devices.map(({ address, name, paired, connected, battery, uuids }) => ({ address, name, paired, connected, battery, uuids, enrolled: state.b1?.address, obd: state.obd?.address, car: state.car?.address,
    enabled: state.config.devices[address]?.enabled, grabbed: state.runtime.grabbed?.includes(address) })));
  if (signature === devicesSignature) return;
  devicesSignature = signature;
  const list = part("devices"); list.replaceChildren();
  if (!devices.length) list.append(element("p", t("empty")));
  for (const device of devices) {
    const card = element("div", null, "bt-device"), name = element("strong", device.name || device.address);
    const isObd = state.obd?.address === device.address, isCar = state.car?.address === device.address;
    const meta = [device.address, device.connected ? t("connected") : device.paired ? t("paired") : "", device.battery != null ? `${t("battery")} ${device.battery}%` : "",
      isCar ? t("carTag") : carMode && device.uuids?.includes(AUDIO_SINK) ? t("carHint") : "",
      carMode ? "" : isObd ? t("obdTag") : device.uuids?.includes(OBD_SERVICE) ? t("obdHint") : ""].filter(Boolean);
    card.append(name, element("div", meta.join(" · ")));
    if (state.config.devices[device.address]) card.append(element("div", `${t(state.config.devices[device.address].enabled ? "mappingOn" : "mappingOff")}${state.runtime.grabbed?.includes(device.address) ? ` · ${t("receiving")}` : ""}`));
    const actions = element("div", null, "bt-actions");
    // Delete = forget the saved connection, like a saved Wi-Fi network: pairing, remote mapping, the OBD2 and the car pick.
    // The device is not hidden; a new scan lists it again.
    const forget = button("forget", async () => {
      if (!await confirmHere(t(isCar ? "carForgetConfirm" : "forgetConfirm"), device.name || device.address)) return;
      await api("forget", { address: device.address });
      if (selected === device.address) { selected = draft = null; dirty = false; renderEditor(); }
    });
    if (carMode) {  // car_audio connects only to the picked MAC (CarAudioAddress), and only a paired car takes sound
      if (isCar) actions.append(button("obdOff", () => api("car-forget")));
      else actions.append(button("carUse", async () => {
        if (device.paired) { await api("car-select", { address: device.address }); return; }
        openAfterPair = null;
        await searchCar();
        await api("pair", { address: device.address });
        pickAfterPair = { address: device.address, operation: "car-select" };
      }));
      if (device.paired) actions.append(forget);
    } else if (device.name === "Carrot-B1" && device.uuids?.includes("db340a90-804c-4ead-af37-8a0e6af754a1")) {
      if (state.b1?.address !== device.address) actions.append(button("b1Register", async () => {
        await api("b1-register", { address: device.address });
      }));
    } else {
      // One device, one use: a Bluetooth remote (BlueZ pairing, then the input mapping) or the OBD2 dongle
      // (obdd connects only to the picked MAC, ObdBleAddress; BLE GATT needs no pairing, a classic PIN dongle is paired
      // here first and then picked: obdd link.rs open_classic).
      const pinUse = () => button("obdPinUse", async () => { openAfterPair = null; await api("pair", { address: device.address }); pickAfterPair = { address: device.address, operation: "obd-select" }; });
      if (isObd) {  // obdd reconnects to a picked dongle by itself: "Not used" (or Delete) clears the pick
        if (!device.paired) actions.append(pinUse());  // picked with the plain button by mistake
        actions.append(button("obdOff", () => api("obd-forget")), forget);
      }
      else if (!device.paired) {
        actions.append(button("remoteUse", async () => { pickAfterPair = null; await api("pair", { address: device.address }); openAfterPair = device.address; }),
          button("obdUse", () => api("obd-select", { address: device.address })), pinUse());
      } else {
        actions.append(button(device.connected ? "disconnect" : "connect", () => api(device.connected ? "disconnect" : "connect", { address: device.address })),
          button("remoteSettings", () => selectDevice(device), false));
        if (device.uuids?.includes(SPP_SERVICE)) actions.append(button("obdUse", () => api("obd-select", { address: device.address })));
        actions.append(forget);
      }
    }
    card.append(actions); list.append(card);
  }
}
function renderPrompt() {
  const prompt = state.prompt;
  if ((prompt?.id || null) === promptId) return;
  promptId = prompt?.id || null; const box = part("prompt"); box.replaceChildren();
  if (!prompt) return;
  box.append(element("h3", t("prompt")), element("p", t("display")), element("strong", prompt.value));
  let input;
  if (["RequestPinCode", "RequestPasskey"].includes(prompt.kind)) {
    input = element("input"); input.placeholder = t("pin"); input.setAttribute("aria-label", t("pin")); input.maxLength = prompt.kind === "RequestPasskey" ? 6 : 16; box.append(input);
  }
  if (!prompt.kind.startsWith("Display")) box.append(button("confirm", () => api("answer", { id: prompt.id, value: input ? input.value : true })));
  box.append(button("cancel", () => api("cancel")));
}
async function refresh() {
  if (!dialog?.open) return;
  state = await api();
  part("status").textContent = preparing ? t("carPreparing") : !state.runtime.stationary ? t("blocked") : state.available ? (state.adapters.some(a => a.discovering) ? t("scanning") : t("ready")) : t("unavailable");
  part("radio").textContent = t(state.radioEnabled ? "off" : "on");
  part("service").textContent = [state.error, !state.runtime.alive && t("noService"), ...Object.values(state.runtime.errors || {}),
    // a paired car has nothing to connect to until car_audio offers its sound: not a failed pairing
    !(carMode && state.pair?.state === "paired") && state.pair?.error].filter(Boolean).join(" · ");
  const firmwareLabel = { current: "fwCurrent", updating: "fwUpdating", "waiting for reboot": "fwVerify", "waiting for build identity": "fwVerify" }[state.b1?.firmware];
  part("b1Status").textContent = state.b1?.address && !carMode ? ["Carrot-B1", state.b1.address, b1StateLabel(state.b1.state), firmwareLabel && t(firmwareLabel)].filter(Boolean).join(" · ") : "";
  part("b1Forget").hidden = !state.b1?.address || carMode;
  const use = carMode ? "car" : "obd", picked = state[use]?.address;
  const pickedName = state.devices.find(d => d.address === picked)?.name;
  part("pickStatus").textContent = picked ? `${t(`${use}Tag`)}: ${[pickedName, picked].filter(Boolean).join(" · ")}` : t(`${use}None`);
  renderDevices(); renderPrompt();
  const paired = openAfterPair && state.devices.find(d => d.address === openAfterPair && d.paired);
  if (paired && !dirty) { openAfterPair = null; selectDevice(paired); }  // "Use as Bluetooth remote": pairing done -> remote settings
  // PIN or car pairing done -> the pick. Wait for the Pair reply (pair.state 'paired'), not the device's Paired flag: BlueZ
  // sets Paired before its SDP browse fills UUIDs, and obdd needs the serial port UUID to pick RFCOMM.
  const pairing = pickAfterPair && state.pair?.address === pickAfterPair.address ? state.pair.state : null;
  if (pairing === "cancelled" || pairing === "error") pickAfterPair = null;  // never pick it later on a remote pairing
  else if (pairing === "paired") { const { address, operation } = pickAfterPair; pickAfterPair = null; await api(operation, { address }); }
  const learning = state.runtime.learning;
  if (draft) {
    part("capture").textContent = (state.runtime.grabbed || []).includes(selected) ? t("grabbed") : t("inactive");
    part("notice").textContent = learning?.address === selected ? `${t("testing")} (${Math.max(0, Math.ceil(learning.until - state.runtime.time))}s)` : dirty ? t("unsaved") : "";
    const events = state.runtime.recent_events || (state.runtime.last_event ? [state.runtime.last_event] : []);
    const fresh = events.filter(e => e.address === selected && !seenEvents.has(e.id));
    for (const event of fresh) {
      seenEvents.add(event.id);
      const sentLabel = ["blinkerLeft", "blinkerRight"].includes(event.action) ? "blinkRequested" : "sent";
      part("event").textContent = `${tokenLabel(event.button)} → ${actionLabel(event.action)} · ${t(event.reason === "test" ? "testEvent" : event.emitted ? sentLabel : "ignored")}`;
    }
    if (learning?.address === selected && learnEvents(draft.mapping, fresh)) { dirty = true; renderMappings(); }
    if (seenEvents.size > 256) seenEvents = new Set(events.map(e => e.id));
  }
  lock();
}
function open(forCar) {  // forCar: only what connecting the car speaker needs (Tools > virtual gear shift)
  if (dialog?.open) return;
  carMode = forCar;
  const title = carMode ? "carTitle" : "title";
  const steps = carMode ? [howTo("car", "carSearch", "carCaution")] : [element("p", t("help")), element("p", t("multi")), howTo("obd", "remoteHow")];
  dialog?.remove(); state = selected = draft = promptId = devicesSignature = openAfterPair = pickAfterPair = null; dirty = false; seenEvents = new Set();
  dialog = element("dialog", null, "carrot-bt-dialog"); dialog.setAttribute("aria-label", t(title));
  const header = element("div", null, "bt-actions"); header.append(element("h2", t(title)), button("close", () => dialog.close(), false));
  const actions = element("div", null, "bt-actions"), radio = button("on", () => api("radio", { enabled: !state.radioEnabled })); radio.dataset.bt = "radio";
  const b1Forget = button("b1Forget", () => api("b1-forget"));
  b1Forget.dataset.bt = "b1Forget"; b1Forget.hidden = true;
  actions.append(b1Forget, radio, button("scan", async () => { if (carMode) await searchCar(); await api("scan"); }), button("cancel", () => api("cancel")));
  dialog.append(header, ...steps, region("status"), region("service"), region("b1Status"), region("pickStatus"), region("error"), actions, region("prompt"), region("devices"), region("editor"));
  part("error").setAttribute("role", "alert"); part("status").setAttribute("role", "status");
  dialog.addEventListener("close", () => { clearTimeout(timer); if (forCar) searchEnd(); /* Test expiry is explicit; closing never silently re-enables commands. */ });
  document.body.append(dialog); dialog.showModal(); lock();
  let pollFailed = false;
  const poll = async () => {
    try { await refresh(); if (pollFailed) part("error").textContent = ""; pollFailed = false; }
    catch (error) { pollFailed = true; part("error").textContent = error.message; }
    finally { if (dialog.open) timer = setTimeout(poll, 250); }
  }; poll();
}
globalThis.CarrotBluetooth = {
  openCar: () => open(true),
  init() {
    const syncButton = () => {
      const button = document.getElementById("btnToolsBluetooth");
      if (button) {
        button.textContent = t("title");
        button.onclick = () => open(false);
      }
    };
    syncButton();
    if (!globalThis.__carrotBluetoothLangBound) {
      globalThis.__carrotBluetoothLangBound = true;
      window.addEventListener("carrot:languagechange", syncButton);
    }
  },
};
