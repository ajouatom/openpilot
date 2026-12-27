import type { Job } from '@carrot/protocol';
import { koNotices, enNotices, zhNotices } from '../../shared/lib/notification-copy/index.ts';

function common(text: typeof koNotices) {
  return {
    title: text.appNotificationsTitle, markAll: text.appNotificationsMarkRead, unread: text.appNotificationsUnread,
    empty: text.appNotificationsEmpty, progress: text.noticesProgress, loadError: text.noticesLoadError,
    clear: text.noticesClear, history: (n: number) => text.noticesHistory.replace('{count}', String(n)),
    visit: (name: string) => text.noticesOpen.replace('{name}', name),
    updateTitle: text.notificationUpdateTitle, updateBody: text.notificationUpdateBody,
    changes: (n: number) => text.noticesChanges.replace('{count}', String(n)),
    done: text.noticesNoOutput, failure: text.noticesFailure,
  };
}

const ko = {
  ...common(koNotices),
  kind: { diagnostics: '기기 진단', log_upload: '로그 전송', git_update: '업데이트', assistant_tools: '도우미 작업' },
  status: {
    queued: '대기 중', running: koNotices.noticesRunning, cancel_requested: '취소 요청 중', cancel_refused: '취소 거부됨',
    succeeded: koNotices.noticesDone, partial_failure: '일부 실패', failed: koNotices.noticesFailed, canceled: '취소됨', interrupted: '결과 미확인',
  },
  results: (ok: number, failed: number, total: number) => '성공 ' + ok + ' · 실패 ' + failed + ' · 전체 ' + total,
  uncertain: '작업이 중단됐습니다. 다시 시도하기 전에 실제 반영 여부를 확인하세요.',
  refused: '작업이 계속 진행됩니다.', pending: '기기에서 취소를 확인하고 있습니다.',
  git: { repair: '파일 복구', cleanup: '로컬 브랜치 정리', recover: '포크 복구', install: '업데이트 설치', switch: '브랜치 전환', restore: '이전 커밋 사용', resume: '브랜치로 돌아가기' },
  failedHint: '아래 작업 화면에서 설정을 확인하고 다시 시도하세요.',
  loading: '알림을 불러오는 중입니다.', retry: '다시 시도', keep: '취소', cancel: '작업 취소',
  confirm: '기기에서 종료된 작업 기록을 지울까요? 진행 중인 작업과 파일은 유지됩니다.',
  tip: {
    restart: '재부팅 필요', update: '업데이트 가능', updated: '업데이트 완료', sent: '로그 전송 완료', sendFailed: '로그 전송 실패',
    added: '설정 추가됨', removed: '설정 삭제됨',
  },
  restartTitle: '재부팅이 필요합니다', restartBody: '재부팅하면 새 버전이 적용됩니다.',
  settingsTitle: '설정 목록이 바뀌었습니다',
  settingsBody: (added: number, removed: number) => [added && '추가 ' + added + '개', removed && '삭제 ' + removed + '개'].filter(Boolean).join(' · '),
  added: '추가', removed: '삭제', more: (n: number) => '외 ' + n + '개',
  clearError: '기록 삭제를 확인하지 못했습니다.', cancelError: '취소 요청을 확인하지 못했습니다.',
};

type Labels = Omit<typeof ko, 'kind' | 'status'> & {
  kind: Record<Job['kind'], string>; status: Record<Job['status'], string>;
};
const en: Labels = {
  ...common(enNotices),
  kind: { diagnostics: 'Device diagnostics', log_upload: 'Log transfer', git_update: 'Update', assistant_tools: 'Assistant task' },
  status: {
    queued: 'Queued', running: enNotices.noticesRunning, cancel_requested: 'Cancel requested', cancel_refused: 'Cancel declined',
    succeeded: enNotices.noticesDone, partial_failure: 'Partially failed', failed: enNotices.noticesFailed, canceled: 'Canceled', interrupted: 'Unconfirmed',
  },
  results: (ok, failed, total) => ok + ' succeeded · ' + failed + ' failed · ' + total + ' total',
  uncertain: 'The task was interrupted. Check what changed before trying again.',
  refused: 'The task is still running.', pending: 'Waiting for the device to confirm cancellation.',
  git: { repair: 'Restore files', cleanup: 'Clean up branches', recover: 'Restore fork', install: 'Install update', switch: 'Switch branch', restore: 'Use an earlier commit', resume: 'Return to branch' },
  failedHint: 'Open the task below to check the settings and try again.',
  loading: 'Loading notifications…', retry: 'Try again', keep: 'Cancel', cancel: 'Cancel task',
  confirm: 'Clear finished tasks from the device? Running tasks and files will be kept.',
  tip: {
    restart: 'Reboot required', update: 'Update available', updated: 'Update complete', sent: 'Logs sent', sendFailed: 'Log transfer failed',
    added: 'Settings added', removed: 'Settings removed',
  },
  restartTitle: 'Reboot required', restartBody: 'The new version is applied after a reboot.',
  settingsTitle: 'The list of settings changed',
  settingsBody: (added, removed) => [added && added + ' added', removed && removed + ' removed'].filter(Boolean).join(' · '),
  added: 'Added', removed: 'Removed', more: n => 'and ' + n + ' more',
  clearError: 'Could not confirm that history was cleared.', cancelError: 'Could not confirm the cancellation request.',
};
const zh: Labels = {
  ...common(zhNotices),
  kind: { diagnostics: '设备诊断', log_upload: '日志传输', git_update: '更新', assistant_tools: '助手任务' },
  status: {
    queued: '等待中', running: zhNotices.noticesRunning, cancel_requested: '已请求取消', cancel_refused: '取消请求被拒绝',
    succeeded: zhNotices.noticesDone, partial_failure: '部分失败', failed: zhNotices.noticesFailed, canceled: '已取消', interrupted: '结果未确认',
  },
  results: (ok, failed, total) => '成功 ' + ok + ' · 失败 ' + failed + ' · 共 ' + total + ' 项',
  uncertain: '任务已中断。重试前请先确认实际结果。',
  refused: '任务仍在运行。', pending: '正在等待设备确认取消。',
  git: { repair: '恢复文件', cleanup: '清理分支', recover: '恢复仓库', install: '安装更新', switch: '切换分支', restore: '使用较早的提交', resume: '返回分支' },
  failedHint: '请打开下方的任务界面，检查设置后重试。',
  loading: '正在加载通知…', retry: '重试', keep: '取消', cancel: '取消任务',
  confirm: '清除设备上已结束的任务记录？正在运行的任务和文件将保留。',
  tip: {
    restart: '需要重启', update: '有可用更新', updated: '更新完成', sent: '日志已传输', sendFailed: '日志传输失败',
    added: '已添加设置', removed: '已删除设置',
  },
  restartTitle: '需要重启', restartBody: '重启后将应用新版本。',
  settingsTitle: '设置列表已更改',
  settingsBody: (added, removed) => [added && '添加 ' + added + ' 项', removed && '删除 ' + removed + ' 项'].filter(Boolean).join(' · '),
  added: '添加', removed: '删除', more: n => '另有 ' + n + ' 项',
  clearError: '无法确认是否已清除记录。', cancelError: '无法确认是否已请求取消。',
};
export const labels = { ko, en, 'zh-Hans': zh };
