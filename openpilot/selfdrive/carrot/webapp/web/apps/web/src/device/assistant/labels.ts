const ko = {
  unsupported: '이 기기에서는 CarrotAssist 연결을 지원하지 않습니다.',
  device: '기기', idle: '연결 안 됨', checking: '연결 확인 중…', unknown: '연결 상태를 확인하지 못했습니다.',
  pending: '기기 승인 대기 중', linked: 'ChatGPT 계정 연결됨', screen: '화면 이동만 연결됨',
  expired: '연결이 만료됐습니다. 새 코드를 받으세요.', disconnected: '연결을 해제했습니다.',
  hint: '로컬 연결 시험입니다. 이 코드는 실제 계정에 사용할 수 없습니다.',
  keep: '새 코드를 받아도 기존 연결은 유지됩니다.',
  create: '연결 코드 받기', renew: '새 코드 받기', code: '기기 승인 코드', copy: '코드 복사',
  expires: (time: string) => time + ' 만료', codeExpired: '코드가 만료됐습니다. 필요하면 새 코드를 받으세요.',
  copied: '코드를 복사했습니다.', manual: '선택한 코드를 직접 복사하세요.',
  refresh: '상태 확인', disconnect: '연결 해제', confirm: 'CarrotAssist 연결을 해제할까요?',
  warning: '이 기기의 연결을 종료하고 이 브라우저에 저장된 도구, 주행, 설정 접근 권한을 취소합니다.',
  cancel: '취소', close: '닫기', codeFailed: '코드를 받지 못했습니다. 다시 시도하세요.',
  checkFailed: '기기와 네트워크를 확인한 뒤 상태를 다시 확인하세요.',
  disconnectFailed: '해제 결과를 받지 못했습니다. 연결 상태를 다시 확인하세요.',
  limited: '요청이 많습니다. 잠시 후 다시 시도하세요.', denied: '기기에서 요청을 거부했습니다.',
};
type Labels = typeof ko;

const en: Labels = {
  unsupported: 'This device does not support CarrotAssist connections.',
  device: 'Device', idle: 'Not connected', checking: 'Checking connection…', unknown: 'Connection status unknown',
  pending: 'Waiting for device approval', linked: 'ChatGPT account connected', screen: 'Screen navigation only',
  expired: 'Connection expired. Get a new code.', disconnected: 'Disconnected',
  hint: 'Local connection test. This code cannot link a real account.',
  keep: 'Getting a new code keeps your current connection active.',
  create: 'Get connection code', renew: 'Get new code', code: 'Device approval code', copy: 'Copy code',
  expires: (time: string) => 'Expires at ' + time, codeExpired: 'Code expired. Get a new one if needed.',
  copied: 'Code copied.', manual: 'Copy the selected code manually.',
  refresh: 'Check status', disconnect: 'Disconnect', confirm: 'Disconnect CarrotAssist?',
  warning: 'This ends the connection for this device and revokes tools, driving and settings access saved in this browser.',
  cancel: 'Cancel', close: 'Close', codeFailed: 'Could not get a code. Try again.',
  checkFailed: 'Check your device and network, then check the connection again.',
  disconnectFailed: 'Could not confirm disconnection. Check the connection again.',
  limited: 'Too many requests. Try again later.', denied: 'This device denied the request.',
};

const zh: Labels = {
  unsupported: '此设备不支持连接 CarrotAssist。',
  device: '设备', idle: '未连接', checking: '正在检查连接…', unknown: '连接状态未知',
  pending: '等待设备授权', linked: '已连接 ChatGPT 账号', screen: '仅支持页面导航',
  expired: '连接已过期，请获取新代码。', disconnected: '已断开连接',
  hint: '本地连接测试。此代码无法关联真实账号。',
  keep: '获取新代码不会中断现有连接。',
  create: '获取连接代码', renew: '获取新代码', code: '设备授权码', copy: '复制授权码',
  expires: (time: string) => time + ' 到期', codeExpired: '代码已过期。如有需要，请获取新代码。',
  copied: '已复制授权码。', manual: '请手动复制选中的代码。',
  refresh: '检查状态', disconnect: '断开连接', confirm: '断开 CarrotAssist 连接？',
  warning: '此操作将断开此设备的连接，并撤销保存在此浏览器中的工具、驾驶和设置访问权限。',
  cancel: '取消', close: '关闭', codeFailed: '无法获取代码，请重试。',
  checkFailed: '请检查设备和网络，然后再次检查连接状态。',
  disconnectFailed: '无法确认是否已断开连接。请重新检查连接状态。',
  limited: '请求过多，请稍后重试。', denied: '设备拒绝了此请求。',
};

export const labels = { ko, en, 'zh-Hans': zh };
