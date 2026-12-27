import type { DeviceLocale } from '@carrot/device-entry';

const ko = {
  title: '터미널 원격 지원',
  scope: '소유자의 터미널을 함께 보고 명령을 보냅니다.',
  pin: '소유자가 알려 준 6자리 PIN', join: '참여', joining: '연결 중', leave: '나가기', end: '연결 종료',
  remaining: '남은 시간', approve_each: (n: number) => `명령별 승인 · ${n}초`, allow_all: '전체 제어', viewOnly: '보기 전용',
  hint: '화면 크기는 소유자의 터미널을 따릅니다. Shift+Tab을 누르면 입력창에서 나갑니다.',
  host: '호스트', send: '보내기', clear: '지우기',
  keyNames: { keys: '터미널 키', up: '위로', down: '아래로', left: '왼쪽', right: '오른쪽' },
  away: '호스트가 터미널을 보고 있지 않습니다', sending: '보내는 중', pending: '소유자 승인 대기 중',
  outcomes: {
    approved: '승인됨', rejected: '명령이 거절되었습니다', expired: '명령 승인이 만료되었습니다', failed: '명령 전송 실패',
  },
  refused: {
    invalid: '한 줄로 된 일반 글자만 보낼 수 있습니다.', forbidden: '지금은 입력할 수 없습니다.',
    conflict: '호스트가 터미널을 보고 있지 않습니다', busy: '지금은 보낼 수 없습니다. 잠시 후 다시 시도하세요.',
    unavailable: '지금은 보낼 수 없습니다. 잠시 후 다시 시도하세요.',
  },
  invalid: 'PIN을 확인하세요.', denied: (n: number) => `PIN이 맞지 않습니다. ${n}번 더 시도할 수 있습니다.`,
  forbidden: 'PIN이 맞지 않습니다. 소유자에게 확인한 뒤 다시 입력하세요.',
  conflict: '이미 참여했습니다.', busy: '지금은 참여할 수 없습니다. 잠시 후 다시 시도하세요.',
  unavailable: 'PIN을 여러 번 틀려 잠겼습니다. 소유자에게 지원을 다시 시작해 달라고 하세요.',
  stopped: '지원 세션이 종료되었습니다.', expired: '지원 시간이 끝났습니다.',
  disconnected: '연결이 끊겼습니다. 다시 참여하려면 페이지를 새로고침하세요.',
  left: '지원 세션에서 나왔습니다.', invalidLink: '지원 주소가 올바르지 않습니다. 소유자에게 새 주소를 요청하세요.',
};

export type Labels = typeof ko;

const en: Labels = {
  title: 'Remote terminal support',
  scope: 'You see the owner’s terminal and can send commands to it.',
  pin: '6-digit PIN from the owner', join: 'Join', joining: 'Connecting…', leave: 'Leave', end: 'Disconnect',
  remaining: 'Time left', approve_each: n => `Approval per command · ${n}s`, allow_all: 'Full control', viewOnly: 'View only',
  hint: 'The size follows the owner’s terminal. Press Shift+Tab to leave the input.',
  host: 'Host', send: 'Send', clear: 'Clear',
  keyNames: { keys: 'Terminal keys', up: 'Up', down: 'Down', left: 'Left', right: 'Right' },
  away: 'The host is not watching the terminal', sending: 'Sending…', pending: 'Waiting for approval',
  outcomes: {
    approved: 'Approved', rejected: 'The command was declined', expired: 'The approval time ran out', failed: 'The command was not sent',
  },
  refused: {
    invalid: 'Only one line of ordinary text can be sent.', forbidden: 'You can’t type right now.',
    conflict: 'The host is not watching the terminal', busy: 'Can’t send right now. Try again shortly.',
    unavailable: 'Can’t send right now. Try again shortly.',
  },
  invalid: 'Check the PIN.', denied: n => `Incorrect PIN. Tries left: ${n}`,
  forbidden: 'Incorrect PIN. Check with the owner and try again.',
  conflict: 'You already joined.', busy: 'Can’t join right now. Try again shortly.',
  unavailable: 'Locked after too many wrong PINs. Ask the owner to start support again.',
  stopped: 'The support session has ended.', expired: 'The support session expired.',
  disconnected: 'Connection lost. Reload the page to rejoin.',
  left: 'You left the support session.', invalidLink: 'This support link is invalid. Ask the owner for a new link.',
};

const zh: Labels = {
  title: '终端远程支持',
  scope: '你可以查看设备所有者的终端并发送命令。',
  pin: '设备所有者提供的 6 位 PIN 码', join: '加入', joining: '正在连接', leave: '退出', end: '断开连接',
  remaining: '剩余时间', approve_each: n => `逐条批准 · ${n} 秒`, allow_all: '完全控制', viewOnly: '仅查看',
  hint: '屏幕大小跟随所有者的终端。按 Shift+Tab 离开输入框。',
  host: '主机', send: '发送', clear: '清除',
  keyNames: { keys: '终端按键', up: '向上', down: '向下', left: '向左', right: '向右' },
  away: '主机未在查看终端', sending: '正在发送', pending: '等待设备所有者批准',
  outcomes: { approved: '已批准', rejected: '命令已被拒绝', expired: '命令批准已超时', failed: '命令发送失败' },
  refused: {
    invalid: '只能发送一行普通文字。', forbidden: '现在无法输入。',
    conflict: '主机未在查看终端', busy: '现在无法发送，请稍后重试。', unavailable: '现在无法发送，请稍后重试。',
  },
  invalid: '请检查 PIN 码。', denied: n => `PIN 码不正确，还可尝试 ${n} 次。`,
  forbidden: 'PIN 码不正确，请与设备所有者确认后重试。',
  conflict: '你已加入。', busy: '现在无法加入，请稍后重试。',
  unavailable: 'PIN 码多次输入错误，已锁定。请联系设备所有者重新开启支持。',
  stopped: '支持会话已结束。', expired: '支持会话已过期。',
  disconnected: '连接已断开。请刷新页面重新加入。',
  left: '你已退出支持会话。', invalidLink: '支持链接无效，请向设备所有者索取新链接。',
};

export const labels: Record<DeviceLocale, Labels> = { ko, en, 'zh-Hans': zh };
