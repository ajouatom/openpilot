import { enNotices, koNotices, zhNotices } from '../lib/notification-copy';

export const notificationDepthKo = {
  ...koNotices,
  noticesConfirm: '이 브라우저의 알림 기록을 지울까요? 진행 중인 작업과 기기 데이터는 그대로 남습니다.',
  noticesClearError: '기록을 지우지 못했습니다. 다시 시도하세요.',
  noticesOutput: '작업 결과',
  noticesNoOutput: '별도 출력 없이 작업을 마쳤습니다.',
  noticesFailure: '작업을 완료하지 못했습니다.',
  noticesChanges: '변경 기록 {count}개',
  noticesPendingCommits: '설치할 커밋 {count}개',
  noticesBackup: '설정 파일을 저장했습니다. 백업 및 복원에서 설정 파일을 관리할 수 있습니다.',
  noticesSimulation: '모의 작업',
  noticesFailedHint: '아래 작업 화면에서 설정을 확인하고 다시 시도하세요.',
} as const;

type NotificationText = Record<keyof typeof notificationDepthKo, string>;

export const notificationDepthEn: NotificationText = {
  ...enNotices,
  noticesConfirm: 'Clear notifications in this browser? Running tasks and device data will be kept.',
  noticesClearError: 'Could not clear the history. Try again.',
  noticesOutput: 'Task output',
  noticesNoOutput: 'The task finished without output.',
  noticesFailure: 'The task could not finish.',
  noticesChanges: 'Changes ({count})',
  noticesPendingCommits: 'Pending commits: {count}',
  noticesBackup: 'Settings were saved to a file. Manage your files in Backup and restore.',
  noticesSimulation: 'Simulated task',
  noticesFailedHint: 'Open the task below to check the settings and try again.',
};

export const notificationDepthZh: NotificationText = {
  ...zhNotices,
  noticesConfirm: '清除此浏览器中的通知记录？正在运行的任务和设备数据将保留。',
  noticesClearError: '未能清除记录，请重试。',
  noticesOutput: '任务结果',
  noticesNoOutput: '任务已完成，没有输出。',
  noticesFailure: '任务未能完成。',
  noticesChanges: '{count} 条更改记录',
  noticesPendingCommits: '有 {count} 个待安装的提交',
  noticesBackup: '已保存设置文件。可在备份与恢复中管理文件。',
  noticesSimulation: '模拟任务',
  noticesFailedHint: '请打开下方的任务界面，检查设置后重试。',
};
