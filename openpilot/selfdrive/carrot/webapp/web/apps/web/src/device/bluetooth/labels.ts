import { remoteCopy } from '@/shared/lib/bluetooth-copy';
import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  remoteCount: '리모컨 {count}대 연결',
  b1: 'Carrot-B1', b1Select: 'B1 선택', b1Forget: 'B1 등록 해제',
  b1Confirm: '이 기기의 자동 연결을 해제할까요? 다시 등록하려면 기기를 검색하세요.',
  b1Replace: '다른 B1을 선택하려면 먼저 기존 등록을 해제하세요.',
  b1State: {
    idle: '대기 중', disabled: '자동 연결 꺼짐', pending: '등록 대기', offline: '연결 대기',
    auth: '인증 중', ready: 'CAN 연결됨', waiting: 'CAN 연결됨', missing: 'CAN 연결 대기',
    sending: '송신 중', driver_override: '레버 우선', error: 'CAN 오류', updating: '업데이트 중',
  },
  b1Firmware: { waiting: '펌웨어 기록 없음', attempt: '펌웨어 전송 시도', current: '마지막 확인 시 최신 펌웨어', uploaded: '펌웨어 전송 완료' },
  unsupported: '이 기기에서는 블루투스를 지원하지 않습니다.', unavailable: '블루투스 어댑터를 찾지 못했습니다.',
  readOnly: '블루투스 상태만 확인할 수 있습니다.', loading: '상태 확인 중', refresh: '새로고침',
  error: '블루투스 상태를 확인하지 못했습니다.', changeError: '요청 결과를 확인하지 못했습니다. 상태를 새로고침하세요.',
  noDongle: '사용 안 함', forgetDongle: 'OBD2 동글 선택도 해제됩니다.',
  scanHint: '리모컨이나 동글을 검색 가능한 상태로 전환하세요.', scanning: '주변 기기를 찾고 있습니다.',
  pairing: '페어링 중', failed: '페어링 실패', confirm: '기기에 표시된 코드와 일치하면 확인하세요.',
  service: '이 기기의 블루투스 서비스 연결을 허용할까요?', connectFailed: '등록했지만 연결하지 못했습니다.',
  authorize: '이 기기와 페어링할까요?', display: '이 코드를 리모컨에 입력하세요.',
  pin: 'PIN (1~16자)', passkey: '패스키 (숫자 1~6자리)', accept: '확인', cancel: '취소', close: '닫기',
  forget: '기기 등록을 해제하고 저장한 버튼 설정을 삭제합니다.', profile: '입력 프로필', generic: '일반',
  save: '저장', saved: '버튼 설정을 저장했습니다.', learn: '버튼 학습', stop: '학습 종료',
  stopError: '학습 종료를 확인하지 못했습니다. 다시 시도하거나 창을 닫으세요.',
  learnHint: '리모컨을 연결하고 프로필을 저장한 후 버튼을 학습하세요.',
  learning: '리모컨 버튼을 누르세요. 학습을 종료하면 동작을 지정할 수 있습니다.',
  unknown: '학습한 버튼 없음', interrupted: '기기 연결 상태가 바뀌었습니다. 상태를 새로고침하세요.',
};

const en: typeof ko = {
  remoteCount: 'Connected remotes: {count}',
  b1: 'Carrot-B1', b1Select: 'Select B1', b1Forget: 'Forget B1',
  b1Confirm: 'Turn off auto-connect for this device? Scan again to register it later.',
  b1Replace: 'Forget the current B1 before selecting another.',
  b1State: {
    idle: 'Idle', disabled: 'Auto-connect off', pending: 'Registration pending', offline: 'Waiting for connection',
    auth: 'Authenticating', ready: 'CAN connected', waiting: 'CAN connected', missing: 'Waiting for CAN',
    sending: 'Transmitting', driver_override: 'Stalk override', error: 'CAN error', updating: 'Updating',
  },
  b1Firmware: { waiting: 'No firmware record', attempt: 'Firmware transfer attempted', current: 'Firmware up to date at last check', uploaded: 'Firmware transferred' },
  unsupported: 'Bluetooth is not supported on this device.', unavailable: 'Bluetooth adapter not found.',
  readOnly: 'Bluetooth status is read-only.', loading: 'Checking status', refresh: 'Refresh',
  error: 'Could not read Bluetooth status.', changeError: 'Could not confirm the change. Refresh to check the current status.',
  noDongle: 'None', forgetDongle: 'This also clears the selected OBD2 dongle.',
  scanHint: 'Make the remote or dongle discoverable before scanning.', scanning: 'Scanning for nearby devices…',
  pairing: 'Pairing', failed: 'Pairing failed', confirm: 'Confirm that the code matches the one on the device.',
  service: 'Allow this Bluetooth service to connect?', connectFailed: 'Paired, but could not connect.',
  authorize: 'Pair with this device?', display: 'Enter this code on the remote.',
  pin: 'PIN (1–16 characters)', passkey: 'Passkey (1–6 digits)', accept: 'Confirm', cancel: 'Cancel', close: 'Close',
  forget: 'Forget this device and delete its saved button mappings?', profile: 'Input profile', generic: 'Generic',
  save: 'Save', saved: 'Button mappings saved.', learn: 'Learn button', stop: 'Stop learning',
  stopError: 'Could not confirm that learning stopped. Try again or close this window.',
  learnHint: 'Connect the remote and save its profile before learning a button.',
  learning: 'Press a button on the remote. Stop learning to assign an action.',
  unknown: 'No buttons learned', interrupted: 'The connection changed. Refresh to check the current status.',
};

const zh: typeof ko = {
  remoteCount: '已连接 {count} 个遥控器',
  b1: 'Carrot-B1', b1Select: '选择 B1', b1Forget: '移除 B1',
  b1Confirm: '要关闭此设备的自动连接吗？以后可重新搜索并注册。',
  b1Replace: '请先移除当前 B1，再选择其他设备。',
  b1State: {
    idle: '待机', disabled: '自动连接已关闭', pending: '等待注册', offline: '等待连接',
    auth: '正在验证', ready: 'CAN 已连接', waiting: 'CAN 已连接', missing: '等待 CAN 连接',
    sending: '正在发送', driver_override: '拨杆优先', error: 'CAN 错误', updating: '正在更新',
  },
  b1Firmware: { waiting: '无固件记录', attempt: '已尝试传输固件', current: '上次检查时固件为最新版本', uploaded: '固件已传输' },
  unsupported: '此设备不支持蓝牙。', unavailable: '未找到蓝牙适配器。',
  readOnly: '只能查看蓝牙状态。', loading: '正在检查状态', refresh: '刷新',
  error: '无法读取蓝牙状态。', changeError: '无法确认更改结果。请刷新以查看当前状态。',
  noDongle: '不使用', forgetDongle: '同时会取消选择此 OBD2 适配器。',
  scanHint: '请先将遥控器或适配器设为可发现状态。', scanning: '正在搜索附近的设备…',
  pairing: '正在配对', failed: '配对失败', confirm: '请确认配对码与设备显示的一致。',
  service: '允许此蓝牙服务连接吗？', connectFailed: '已配对，但连接失败。',
  authorize: '要与此设备配对吗？', display: '请在遥控器上输入此代码。',
  pin: 'PIN 码（1 至 16 个字符）', passkey: '配对密钥（1 至 6 位数字）', accept: '确认', cancel: '取消', close: '关闭',
  forget: '取消设备配对并删除已保存的按键映射？', profile: '输入配置', generic: '通用',
  save: '保存', saved: '已保存按键映射。', learn: '学习按键', stop: '停止学习',
  stopError: '无法确认学习是否已停止。请重试或关闭此窗口。',
  learnHint: '请先连接遥控器并保存配置，然后学习按键。',
  learning: '请按遥控器上的按键。停止学习后即可分配操作。',
  unknown: '尚未学习按键', interrupted: '设备连接状态已更改。请刷新以查看当前状态。',
};

const local = { ko, en, 'zh-Hans': zh };
export function bluetoothLabels(locale: Locale) {
  return { ...remoteCopy[locale], ...local[locale] };
}

export type Labels = ReturnType<typeof bluetoothLabels>;
