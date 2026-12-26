export const koNotices = {
  appNotifications: '알림', appNotificationsTitle: '알림', appNotificationsMarkRead: '모두 읽음',
  appNotificationsUnread: '읽지 않음', appNotificationsEmpty: '새 알림이 없습니다.',
  noticesHistory: '최근 작업 {count}개', noticesClear: '기록 지우기',
  noticesLoadError: '기기 작업 기록을 불러오지 못했습니다.', noticesProgress: '작업 진행률',
  noticesRunning: '진행 중', noticesDone: '완료', noticesFailed: '실패', noticesOpen: '{name} 열기',
  notificationUpdateTitle: '업데이트 준비됨', notificationUpdateBody: '새 빌드를 적용할 수 있습니다.',
  noticesChanges: '변경 기록 {count}개', noticesNoOutput: '별도 출력 없이 작업을 마쳤습니다.', noticesFailure: '작업을 완료하지 못했습니다.',
};
type Text = Record<keyof typeof koNotices, string>;
export const enNotices: Text = {
  appNotifications: 'Notifications', appNotificationsTitle: 'Notifications', appNotificationsMarkRead: 'Mark all read',
  appNotificationsUnread: 'Unread', appNotificationsEmpty: 'No new notifications.',
  noticesHistory: '{count} recent tasks', noticesClear: 'Clear history',
  noticesLoadError: 'Could not load device tasks.', noticesProgress: 'Task progress',
  noticesRunning: 'Running', noticesDone: 'Done', noticesFailed: 'Failed', noticesOpen: 'Open {name}',
  notificationUpdateTitle: 'Update ready', notificationUpdateBody: 'A new build is ready to apply.',
  noticesChanges: 'Changes ({count})', noticesNoOutput: 'The task finished without output.', noticesFailure: 'The task could not finish.',
};
export const zhNotices: Text = {
  appNotifications: '通知', appNotificationsTitle: '通知', appNotificationsMarkRead: '全部标为已读',
  appNotificationsUnread: '未读', appNotificationsEmpty: '没有新通知。',
  noticesHistory: '最近 {count} 项任务', noticesClear: '清除记录',
  noticesLoadError: '无法加载设备任务记录。', noticesProgress: '任务进度',
  noticesRunning: '进行中', noticesDone: '已完成', noticesFailed: '失败', noticesOpen: '打开{name}',
  notificationUpdateTitle: '更新已就绪', notificationUpdateBody: '可以应用新的构建。',
  noticesChanges: '{count} 条更改记录', noticesNoOutput: '任务已完成，没有输出。', noticesFailure: '任务未能完成。',
};
