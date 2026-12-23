import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  open: '지원', active: '지원 중', waiting: (n: number) => `${n} 건 승인 대기`, pending: (count: number) => `승인 대기 ${count}건`,
  title: '터미널 지원', check: '지원 확인', ended: '지원 세션이 종료되었습니다.',
  scope: '이 컴퓨터에서만 터미널 상태와 화면 크기를 공유합니다.',
  duration: '지원 시간', minutes: (n: number) => `${n}분`, seconds: (n: number) => `${n}초`,
  mode: '진단 승인', approve_each: '요청마다 승인', allow_all: '자동 승인',
  automatic: '한 번에 게스트 한 명이 두 가지 진단을 승인 없이 요청할 수 있습니다.',
  timeout: '승인 대기 시간', note: '메모 (선택)', start: '지원 시작', stop: '지원 종료',
  left: (time: string) => `${time} 남음`, guests: (n: number) => `게스트 ${n}명`,
  url: '게스트 주소', pin: 'PIN', copyUrl: '주소 복사', copyPin: 'PIN 복사',
  copiedUrl: '게스트 주소를 복사했습니다.', copiedPin: 'PIN을 복사했습니다.', manual: '선택한 내용을 직접 복사하세요.',
  missingPin: '지원을 시작한 터미널 화면을 벗어나거나 다시 연결하면 PIN이 사라집니다. 새 PIN이 필요하면 지원을 종료하고 다시 시작하세요.',
  keep: '창을 닫아도 지원은 계속됩니다.', status: '터미널 상태 조회', size: '터미널 크기 조회',
  approve: '승인', reject: '거절', retry: '지원 다시 연결',
  lost: '지원 연결이 끊겼습니다. 세션이 계속될 수 있으니 다시 연결해 확인하세요.',
  invalid: '지원 설정을 확인하세요.', conflict: '세션이나 요청이 변경되었습니다. 현재 상태를 확인하세요.',
  forbidden: '이 요청을 처리할 권한이 없습니다.', busy: '지원 요청이 많습니다. 잠시 후 다시 시도하세요.',
  unavailable: '지금은 진단을 사용할 수 없습니다. 잠시 후 다시 시도하세요.',
};

const en: typeof ko = {
  open: 'Support', active: 'Support active', waiting: n => `${n} pending`, pending: n => `Pending (${n})`,
  title: 'Terminal support', check: 'Check support', ended: 'Support session ended.',
  scope: 'Guests can check terminal status and size on this computer only.',
  duration: 'Duration', minutes: n => `${n} min`, seconds: n => `${n} sec`,
  mode: 'Diagnostics', approve_each: 'Ask each time', allow_all: 'Auto-approve',
  automatic: 'One guest at a time can run both checks without asking for approval.',
  timeout: 'Approval timeout', note: 'Note (optional)', start: 'Start support', stop: 'End support',
  left: time => `${time} left`, guests: n => `Guests connected: ${n}`,
  url: 'Guest URL', pin: 'PIN', copyUrl: 'Copy URL', copyPin: 'Copy PIN',
  copiedUrl: 'Guest URL copied.', copiedPin: 'PIN copied.', manual: 'Copy the selected text manually.',
  missingPin: 'The PIN disappears when you leave the original terminal or reconnect. End support and start again for a new PIN.',
  keep: 'Support continues when you close this window.', status: 'Check terminal status', size: 'Check terminal size',
  approve: 'Approve', reject: 'Reject', retry: 'Reconnect support',
  lost: 'Support disconnected. Reconnect to check whether the session is still active.',
  invalid: 'Check the support settings.', conflict: 'The session or request changed. Check its current status.',
  forbidden: 'You don’t have permission for this request.', busy: 'Too many support requests. Try again shortly.',
  unavailable: 'Diagnostics are unavailable. Try again shortly.',
};

const zh: typeof ko = {
  open: '支持', active: '支持中', waiting: n => `${n} 项待批准`, pending: n => `待批准 ${n} 项`,
  title: '终端支持', check: '检查支持', ended: '支持会话已结束。',
  scope: '访客仅可在本机查看终端状态和尺寸。',
  duration: '支持时长', minutes: n => `${n} 分钟`, seconds: n => `${n} 秒`,
  mode: '诊断审批', approve_each: '逐次批准', allow_all: '自动批准',
  automatic: '每次仅允许一位访客执行这两项检查，无需逐次批准。',
  timeout: '审批时限', note: '备注（可选）', start: '开始支持', stop: '结束支持',
  left: time => `剩余 ${time}`, guests: n => `已连接 ${n} 位访客`,
  url: '访客地址', pin: 'PIN 码', copyUrl: '复制地址', copyPin: '复制 PIN 码',
  copiedUrl: '已复制访客地址。', copiedPin: '已复制 PIN 码。', manual: '请手动复制所选内容。',
  missingPin: '离开启动支持的终端页面或重新连接后，PIN 码将消失。如需新的 PIN 码，请结束支持并重新开始。',
  keep: '关闭此窗口后，支持会话仍会继续。', status: '查看终端状态', size: '查看终端尺寸',
  approve: '批准', reject: '拒绝', retry: '重新连接支持',
  lost: '支持连接已断开。请重新连接，确认会话是否仍在进行。',
  invalid: '请检查支持设置。', conflict: '会话或请求已更改，请查看当前状态。',
  forbidden: '你无权处理此请求。', busy: '支持请求过多，请稍后重试。',
  unavailable: '诊断暂不可用，请稍后重试。',
};

export const ownerLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
