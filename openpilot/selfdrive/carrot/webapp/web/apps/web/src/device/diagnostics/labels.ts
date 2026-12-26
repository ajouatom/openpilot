import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  cancel: '취소', close: '닫기', failed: '로그를 가져오지 못했습니다. 기기 연결을 확인하세요.',
  denied: '이 작업을 수행할 권한이 없습니다.', download: '로그 저장',
  downloadFailed: '파일을 준비하지 못했습니다. 화면의 내용을 선택해 복사하세요.', ready: '미리보기가 준비됐습니다.',
  review: '현재 세션의 출력입니다. 민감 정보를 가렸지만 저장하거나 전송하기 전에 확인하세요.',
  captured: (n: number) => `로그를 캡처했습니다. ${n}줄`, preview: 'tmux 로그', capturing: 'tmux 출력 가져오는 중', recapture: '다시 캡처',
  send: '전송', sendTitle: '전송할 로그', sending: '전송 중', sent: '전송을 마쳤습니다.',
  target: '화면의 로그를 다음 서버로 보냅니다.', noTarget: '설정된 전송 대상이 없습니다.',
  stale: '로그가 만료됐거나 전송 대상이 바뀌었습니다. 다시 전송하면 로그를 새로 캡처합니다.',
  sendUnknown: '수신을 확인하지 못했습니다. 다시 전송하기 전에 서버를 확인하세요.',
};

const en: typeof ko = {
  cancel: 'Cancel', close: 'Close', failed: 'Could not load the log. Check the device connection.',
  denied: 'You do not have permission for this action.', download: 'Save log',
  downloadFailed: 'Could not prepare the file. Select and copy the text on this screen.', ready: 'Preview ready.',
  review: 'Output of the current session. Sensitive values are masked. Check it before saving or sending.',
  captured: n => n === 1 ? 'Captured 1 line.' : `Captured ${n} lines.`, preview: 'tmux log', capturing: 'Capturing tmux output', recapture: 'Capture again',
  send: 'Send', sendTitle: 'Log to send', sending: 'Sending', sent: 'The server received the log.',
  target: 'The log on this screen will go to this server:', noTarget: 'No destination configured.',
  stale: 'The log expired or the destination changed. Sending again captures a new log.',
  sendUnknown: 'Delivery is unconfirmed. Check the server before sending again.',
};

const zh: typeof ko = {
  cancel: '取消', close: '关闭', failed: '无法加载日志。请检查设备连接。',
  denied: '没有执行此操作的权限。', download: '保存日志',
  downloadFailed: '无法准备文件。请选择并复制此页面上的内容。', ready: '预览已就绪。',
  review: '当前会话的输出。敏感信息已隐藏，保存或发送前请检查。',
  captured: n => `已捕获日志，共 ${n} 行`, preview: 'tmux 日志', capturing: '正在捕获 tmux 输出', recapture: '重新捕获',
  send: '发送', sendTitle: '待发送日志', sending: '正在发送', sent: '发送完成。',
  target: '页面上的日志将发送至以下服务器。', noTarget: '未配置发送目标。',
  stale: '日志已过期或发送目标已更改。再次发送时将重新捕获。',
  sendUnknown: '无法确认是否送达。再次发送前请检查服务器。',
};

export const labels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
