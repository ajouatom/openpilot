import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '선택 전송', heading: '전송', recent: (n: number) => `최근 ${n}개 구간 전송`,
  history: '전송 기록', noHistory: '전송 기록이 없습니다.', historyError: '전송 기록을 불러오지 못했습니다.',
  send: '전송',
  server: '업로드 서버', scope: '전송 범위', list: '파일 목록',
  standard: '기본 파일', standardHint: 'qcamera + rlog',
  all: '모든 파일', allHint: 'ecamera·fcamera 등 폴더의 모든 파일을 포함합니다.',
  available: (n: number, total: number) => `${total}개 구간 중 ${n}개만 전송할 수 있습니다.`,
  rate: (size: string) => `${size}/초`,
  error: '업로드 서버 또는 전송할 파일을 확인할 수 없습니다.',
  changed: '전송 대상이나 파일이 변경되었습니다. 목록을 다시 확인하세요.',
  unknown: '전송 접수 여부를 확인하지 못했습니다. 다시 보내기 전에 전송 기록을 확인하세요.',
  details: '로그 전송', view: '전송 결과 보기', keeps: '이 창을 닫아도 전송은 계속됩니다.', failed: '전송 실패 구간', progress: '전송 진행률', cancel: '전송 취소',
  phase: { preparing: '파일 준비 중', uploading: '전송 중', checking: '결과 확인 중', succeeded: '전송 완료', failed: '전송 실패', canceled: '전송 취소됨' },
  result: (n: number, total: number) => `구간 ${n}/${total}개 완료`, failedHint: '파일이나 서버 설정을 확인한 뒤 다시 시도하세요.',
  incomplete: '서버에서 완료 보고를 확인하지 못했습니다.',
  notified: 'Discord 채널에 결과를 보냈습니다.',
  notifyFailed: 'Discord 채널에 결과를 보내지 못했습니다. 아래 내용을 복사해 직접 올려 주세요.',
  share: 'Discord 공유 내용', shareHint: '분석을 요청할 때 붙여넣으세요.', copy: '복사', copied: '복사했습니다.',
  copyManually: '선택된 내용을 직접 복사하세요.', readError: '전송 상태를 확인하지 못했습니다.',
  missing: '이 전송의 상세 기록이 더 이상 남아 있지 않습니다.',
};

type Labels = typeof ko;

const en: Labels = {
  title: 'Send selected', heading: 'Send', recent: n => `Send latest ${n} segments`,
  history: 'Transfers', noHistory: 'No transfers yet.', historyError: 'Could not load transfers.',
  send: 'Send',
  server: 'Upload server', scope: 'Files to send', list: 'File list',
  standard: 'Default files', standardHint: 'qcamera + rlog',
  all: 'All files', allHint: 'Includes every file in the folders, such as ecamera and fcamera.',
  available: (n, total) => `Only ${n} of ${total} segments can be sent.`,
  rate: size => `${size}/s`,
  error: 'Upload server or files unavailable.',
  changed: 'The destination or files changed. Check the list again.',
  unknown: 'Could not confirm the transfer request. Check Transfers before sending again.',
  details: 'Log transfer', view: 'View transfer', keeps: 'The transfer continues when you close this window.', failed: 'Failed segments', progress: 'Transfer progress', cancel: 'Cancel transfer',
  phase: { preparing: 'Preparing files', uploading: 'Sending', checking: 'Checking results', succeeded: 'Complete', failed: 'Transfer failed', canceled: 'Canceled' },
  result: (n, total) => `${n} of ${total} segments completed`, failedHint: 'Check the files and server settings, then try again.',
  incomplete: 'Server did not acknowledge the completion report.',
  notified: 'The result was posted to the Discord channel.',
  notifyFailed: 'Could not post the result to the Discord channel. Copy the text below and post it yourself.',
  share: 'Text for Discord', shareHint: 'Paste it when you ask for an analysis.', copy: 'Copy', copied: 'Copied.',
  copyManually: 'Copy the selected text manually.', readError: 'Could not check the transfer status.',
  missing: 'Details of this transfer are no longer available.',
};

const zh: Labels = {
  title: '发送所选', heading: '发送', recent: n => `发送最近 ${n} 个片段`,
  history: '传输记录', noHistory: '暂无传输记录。', historyError: '无法加载传输记录。',
  send: '发送',
  server: '上传服务器', scope: '传输范围', list: '文件列表',
  standard: '默认文件', standardHint: 'qcamera + rlog',
  all: '全部文件', allHint: '包含文件夹中的所有文件，如 ecamera 和 fcamera。',
  available: (n, total) => `${total} 个片段中仅可发送 ${n} 个。`,
  rate: size => `${size}/秒`,
  error: '无法获取上传服务器或文件信息。',
  changed: '目标服务器或文件已变更，请重新确认列表。',
  unknown: '无法确认是否已受理传输请求。再次发送前请先查看传输记录。',
  details: '日志传输', view: '查看传输结果', keeps: '关闭此窗口后传输仍会继续。', failed: '发送失败的片段', progress: '传输进度', cancel: '取消传输',
  phase: { preparing: '正在准备文件', uploading: '正在发送', checking: '正在确认结果', succeeded: '已完成', failed: '传输失败', canceled: '已取消' },
  result: (n, total) => `已完成 ${n}/${total} 个片段`, failedHint: '请检查文件和服务器设置后重试。',
  incomplete: '未收到服务器的完成确认。',
  notified: '结果已发送到 Discord 频道。',
  notifyFailed: '未能将结果发送到 Discord 频道。请复制下方内容自行发布。',
  share: 'Discord 分享内容', shareHint: '请求分析时粘贴此内容。', copy: '复制', copied: '已复制。',
  copyManually: '请手动复制选中的文本。', readError: '无法查询传输状态。',
  missing: '此传输的详细记录已不可用。',
};

export const uploadLabels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
