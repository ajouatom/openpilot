import type { UploadPreview } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '선택 전송', recent: '최근 구간 전송', send: '전송', sending: '전송 요청 중',
  server: '업로드 서버', scope: '전송 범위', count: '최근 구간 수', list: '전송할 구간',
  standard: '기본 파일', standardHint: '전체 로그(rlog)와 저장된 저용량 영상(qcamera)',
  all: '모든 파일', allHint: '운전자 영상이 있으면 함께 전송됩니다.',
  available: (n: number, total: number) => `${total}개 구간 중 ${n}개만 전송할 수 있습니다.`,
  breakdown: ({ qcamera, rlog, other }: UploadPreview['file_counts']) =>
    [`저용량 영상 ${qcamera}개`, `전체 로그 ${rlog}개`, `기타 ${other}개`],
  rate: (size: string) => `${size}/초`,
  empty: '전송할 파일이 없습니다.', error: '업로드 서버와 전송할 파일을 확인하지 못했습니다.',
  changed: '전송 대상이나 파일이 변경되었습니다. 목록을 다시 확인하세요.',
  unknown: '전송 접수 여부를 확인하지 못했습니다. 다시 보내기 전에 알림에서 전송 기록을 확인하세요.',
  details: '전송 상세', failed: '전송 실패 구간', progress: '파일 전송 진행률', cancel: '전송 취소',
  background: '창을 닫아도 전송이 계속됩니다. 알림에서 진행 상황을 확인하세요.',
  complete: '서버에서 완료 보고를 확인했습니다.', incomplete: '서버에서 완료 보고를 확인하지 못했습니다.',
  notified: 'Discord 알림을 보냈습니다.', notifyFailed: 'Discord 알림을 보내지 못했습니다.',
  retry: '수신 미확인 구간 재전송', readError: '전송 상태를 확인하지 못했습니다.',
  missing: '이 전송의 상세 기록이 더 이상 남아 있지 않습니다.',
};

type Labels = typeof ko;

const en: Labels = {
  title: 'Send selected', recent: 'Send recent segments', send: 'Send', sending: 'Submitting transfer',
  server: 'Upload server', scope: 'Files to send', count: 'Recent segment count', list: 'Segments to send',
  standard: 'Default files', standardHint: 'Full log (rlog) and low-resolution video (qcamera) if available',
  all: 'All files', allHint: 'Includes driver camera footage when available.',
  available: (n, total) => `Only ${n} of ${total} segments can be sent.`,
  breakdown: ({ qcamera, rlog, other }) => [
    qcamera === 1 ? '1 low-res video' : `${qcamera} low-res videos`,
    rlog === 1 ? '1 full log' : `${rlog} full logs`,
    other === 1 ? '1 other file' : `${other} other files`,
  ],
  rate: size => `${size}/s`,
  empty: 'No files to send.', error: 'Could not check the upload server or files.',
  changed: 'The destination or files changed. Check the list again.',
  unknown: 'Could not confirm the transfer request. Check Notifications before sending again.',
  details: 'Transfer details', failed: 'Failed segments', progress: 'File transfer progress', cancel: 'Cancel transfer',
  background: 'The transfer continues when you close this window. Check Notifications for progress.',
  complete: 'Server acknowledged the completion report.', incomplete: 'Server did not acknowledge the completion report.',
  notified: 'Discord notification sent.', notifyFailed: 'Could not send the Discord notification.',
  retry: 'Retry unconfirmed segments', readError: 'Could not check the transfer status.',
  missing: 'Details of this transfer are no longer available.',
};

const zh: Labels = {
  title: '发送所选', recent: '发送最近的片段', send: '发送', sending: '正在提交传输请求',
  server: '上传服务器', scope: '传输范围', count: '最近片段数', list: '待发送片段',
  standard: '默认文件', standardHint: '完整日志（rlog）及已保存的低分辨率视频（qcamera）',
  all: '全部文件', allHint: '如有驾驶员视频，也将一并发送。',
  available: (n, total) => `${total} 个片段中仅可发送 ${n} 个。`,
  breakdown: ({ qcamera, rlog, other }) => [`低分辨率视频 ${qcamera}`, `完整日志 ${rlog}`, `其他 ${other}`],
  rate: size => `${size}/秒`,
  empty: '没有可发送的文件。', error: '无法确认上传服务器或待发送文件。',
  changed: '目标服务器或文件已变更，请重新确认列表。',
  unknown: '无法确认是否已受理传输请求。再次发送前请先在通知中查看传输记录。',
  details: '传输详情', failed: '发送失败的片段', progress: '文件传输进度', cancel: '取消传输',
  background: '关闭窗口后将继续传输。可在通知中查看进度。',
  complete: '服务器已确认完成报告。', incomplete: '未收到服务器的完成确认。',
  notified: 'Discord 通知已发送。', notifyFailed: '未能发送 Discord 通知。',
  retry: '重发未确认的片段', readError: '无法查询传输状态。',
  missing: '此传输的详细记录已不可用。',
};

export const uploadLabels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
