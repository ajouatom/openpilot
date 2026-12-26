import type { Locale } from '@/shared/lib/shell-copy';

// Wording of the 6999 page of the previous web.
const ko = {
  terminal: '터미널', update: '업데이트', theme: '테마', system: '시스템', light: '라이트', dark: '다크', cancel: '취소', close: '닫기',
  connecting: '연결중...', connected: '연결됨', reconnecting: '재연결중...',
  support: '지원', title: '원격 지원', start: '시작', stop: '중지', issue: '증상', issueHint: '증상 메모(선택)',
  duration: '공유 시간', mode: '명령 권한', approve_each: '항상 확인', allow_all: '전체 허용', timeout: '승인 대기 시간',
  minutes: (n: number) => n === 60 ? '1시간' : `${n}분`, seconds: (n: number) => `${n}초`,
  idle: '대기', stopped: '중지됨', expired: '만료됨',
  steps: { page: '지원 페이지 시작 중', download: '처음 한 번 연결 프로그램을 받는 중', tunnel: '보안 터널 시작 중' },
  noticing: '당근 서버로 알림 전송 중',
  waiting: (time: string) => `대기 ${time}`, joined: (time: string) => `접속 ${time}`, allowing: (time: string) => `전체허용 ${time}`,
  statusWaiting: (time: string, n: number) => `대기중 ${time} · 접속자 ${n}`,
  statusJoined: (time: string, n: number) => `접속됨 ${time} · 접속자 ${n}`,
  statusPending: (time: string, n: number) => `명령 대기 ${time} · ${n}개 승인 필요`,
  statusAll: (time: string, n: number) => `전체 허용 ${time} · 접속자 ${n}`,
  started: '원격 지원을 시작했습니다', ended: '원격 지원을 중지했습니다',
};

const en: typeof ko = {
  terminal: 'Terminal', update: 'Update', theme: 'Theme', system: 'System', light: 'Light', dark: 'Dark', cancel: 'Cancel', close: 'Close',
  connecting: 'Connecting...', connected: 'Connected', reconnecting: 'Reconnecting...',
  support: 'Support', title: 'Remote Support', start: 'Start', stop: 'Stop', issue: 'Issue', issueHint: 'Optional issue note',
  duration: 'Share time', mode: 'Command permission', approve_each: 'Always ask', allow_all: 'Allow all', timeout: 'Approval timeout',
  minutes: n => n === 60 ? '1h' : `${n}m`, seconds: n => `${n}s`,
  idle: 'Idle', stopped: 'Stopped', expired: 'Expired',
  steps: { page: 'Starting support page', download: 'Downloading the connection program (first time only)', tunnel: 'Starting secure tunnel' },
  noticing: 'Sending Carrot server notification',
  waiting: time => `Waiting ${time}`, joined: time => `Connected ${time}`, allowing: time => `Allow all ${time}`,
  statusWaiting: (time, n) => `Waiting ${time} · Guest ${n}`,
  statusJoined: (time, n) => `Connected ${time} · Guest ${n}`,
  statusPending: (time, n) => `Command pending ${time} · ${n} approval`,
  statusAll: (time, n) => `Allow all ${time} · Guest ${n}`,
  started: 'Remote support started', ended: 'Remote support stopped',
};

const zh: typeof ko = {
  terminal: '终端', update: '更新', theme: '主题', system: '系统', light: '浅色', dark: '深色', cancel: '取消', close: '关闭',
  connecting: '连接中...', connected: '已连接', reconnecting: '重连中...',
  support: '支持', title: '远程支持', start: '开始', stop: '停止', issue: '问题', issueHint: '可选问题备注',
  duration: '共享时间', mode: '命令权限', approve_each: '始终确认', allow_all: '全部允许', timeout: '批准超时',
  minutes: n => n === 60 ? '1小时' : `${n}分钟`, seconds: n => `${n}秒`,
  idle: '空闲', stopped: '已停止', expired: '已过期',
  steps: { page: '正在启动支持页面', download: '首次使用，正在下载连接程序', tunnel: '正在启动安全隧道' },
  noticing: '正在发送 Carrot 服务器通知',
  waiting: time => `等待 ${time}`, joined: time => `已连接 ${time}`, allowing: time => `全部允许 ${time}`,
  statusWaiting: (time, n) => `等待中 ${time} · 访客 ${n}`,
  statusJoined: (time, n) => `已连接 ${time} · 访客 ${n}`,
  statusPending: (time, n) => `命令等待 ${time} · ${n} 个待批准`,
  statusAll: (time, n) => `全部允许 ${time} · 访客 ${n}`,
  started: '远程支持已启动', ended: '远程支持已停止',
};

export const labels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
