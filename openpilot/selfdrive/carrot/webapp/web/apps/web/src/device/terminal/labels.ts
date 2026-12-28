import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '터미널', input: '터미널 입력', keys: '터미널 키', enter: '입력', clear: '지우기', detach: '분리', copy: '복사', paste: '붙여넣기', arrows: '방향키',
  up: '위로', down: '아래로', left: '왼쪽', right: '오른쪽', reconnect: '다시 연결', end: '세션 종료',
  cleared: '터미널 출력을 지웠습니다.', reconnected: '터미널에 다시 연결했습니다.', interrupted: '터미널 키 Ctrl+C', path: '경로',
  connecting: '연결 중', connected: '연결됨', disconnected: '연결 끊김', reconnecting: '다시 연결 중', detached: '분리됨',
  ending: '종료 중', exited: '세션 종료됨', unsupported: '이 기기에서는 터미널을 사용할 수 없습니다.',
  cancel: '취소', close: '닫기',
  warning: '이 세션에 연결된 모든 탭이 끊기고 실행 중인 작업이 중단될 수 있습니다. 작업을 계속하려면 분리를 선택하세요.',
  hint: 'Tab은 터미널로 보냅니다. Shift+Tab을 누르면 입력창에서 나가고, F6을 누르면 터미널 키로 이동합니다.',
  busy: '출력이 많아 읽기를 멈췄습니다. 위로 스크롤해 확인하세요.',
};

const en: typeof ko = {
  title: 'Terminal', input: 'Terminal input', keys: 'Terminal keys', enter: 'Enter', clear: 'Clear', detach: 'Detach', copy: 'Copy', paste: 'Paste', arrows: 'Arrow keys',
  up: 'Up', down: 'Down', left: 'Left', right: 'Right', reconnect: 'Reconnect', end: 'End session',
  cleared: 'Terminal output cleared.', reconnected: 'Terminal reconnected.', interrupted: 'Terminal key Ctrl+C', path: 'Path',
  connecting: 'Connecting', connected: 'Connected', disconnected: 'Disconnected', reconnecting: 'Reconnecting', detached: 'Detached',
  ending: 'Ending session', exited: 'Session ended', unsupported: 'The terminal is unavailable on this device.',
  cancel: 'Cancel', close: 'Close',
  warning: 'All tabs connected to this session will disconnect. Running tasks may stop. Choose Detach to leave them running.',
  hint: 'Tab goes to the terminal. Press Shift+Tab to leave the input or F6 to focus the terminal keys.',
  busy: 'Too much output to read aloud. Scroll up to review it.',
};

const zh: typeof ko = {
  title: '终端', input: '终端输入', keys: '终端按键', enter: '回车', clear: '清除', detach: '分离', copy: '复制', paste: '粘贴', arrows: '方向键',
  up: '向上', down: '向下', left: '向左', right: '向右', reconnect: '重新连接', end: '结束会话',
  cleared: '已清空终端输出。', reconnected: '终端已重新连接。', interrupted: '终端按键 Ctrl+C', path: '路径',
  connecting: '正在连接', connected: '已连接', disconnected: '连接断开', reconnecting: '正在重新连接', detached: '已断开',
  ending: '正在结束会话', exited: '会话已结束', unsupported: '此设备无法使用终端。',
  cancel: '取消', close: '关闭',
  warning: '连接到此会话的所有标签页都会断开，正在运行的任务可能会中断。要让任务继续运行，请选择“分离”。',
  hint: 'Tab 键会发送到终端。按 Shift+Tab 离开输入框，按 F6 移到终端按键。',
  busy: '输出过多，已暂停朗读。请向上滚动查看。',
};

export const labels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
