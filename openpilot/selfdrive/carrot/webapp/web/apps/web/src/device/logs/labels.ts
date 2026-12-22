import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  routes: (n: number) => `주행 ${n}건`,
  segments: (n: number) => `구간 ${n}개`,
  segment: (n: number) => `구간 ${n}`,
  selected: (n: number) => `${n}개 선택`,
  options: '로그 설정', refresh: '주행 목록 새로고침', unsupported: '이 기기에서는 주행 기록을 볼 수 없습니다.',
  loading: '불러오는 중', retry: '다시 시도', moreRoutes: '주행 더 보기', moreSegments: '구간 더 보기',
  noRoutes: '저장된 주행이 없습니다.', noSegments: '저장된 구간이 없습니다.',
  routeError: '주행 목록을 불러오지 못했습니다.', segmentError: '구간을 불러오지 못했습니다.',
  recentError: '최근 구간을 확인하지 못했습니다.', noVideo: '영상 없음',
  show: '구간 보기', hide: '구간 접기', selectAll: '전체 선택', deselectAll: '전체 해제',
  mark: '최근 구간으로 표시', recent: '최근 구간', asc: '오래된 순', desc: '최신순',
  sort: (order: string) => `${order}으로 정렬`,
};

export type Labels = typeof ko;

const en: Labels = {
  routes: n => n === 1 ? '1 drive' : `${n} drives`,
  segments: n => n === 1 ? '1 segment' : `${n} segments`,
  segment: n => `Segment ${n}`, selected: n => `${n} selected`,
  options: 'Log settings', refresh: 'Refresh drives', unsupported: 'Drive logs are unavailable on this device.',
  loading: 'Loading', retry: 'Retry', moreRoutes: 'Load more drives', moreSegments: 'Load more segments',
  noRoutes: 'No drives saved.', noSegments: 'No segments saved.',
  routeError: 'Could not load drives.', segmentError: 'Could not load segments.',
  recentError: 'Could not confirm the last viewed segment.', noVideo: 'No video',
  show: 'Show segments', hide: 'Hide segments', selectAll: 'Select all', deselectAll: 'Deselect all',
  mark: 'Mark as last viewed', recent: 'Last viewed', asc: 'Oldest first', desc: 'Newest first',
  sort: order => `Sort segments, ${order.toLowerCase()}`,
};

const zh: Labels = {
  routes: n => `${n} 次行程`, segments: n => `${n} 个片段`, segment: n => `片段 ${n}`,
  selected: n => `已选 ${n} 个`,
  options: '日志设置', refresh: '刷新行程列表', unsupported: '此设备不支持查看行车记录。',
  loading: '正在加载', retry: '重试', moreRoutes: '加载更多行程', moreSegments: '加载更多片段',
  noRoutes: '没有已保存的行程。', noSegments: '没有已保存的片段。',
  routeError: '无法加载行程列表。', segmentError: '无法加载片段。',
  recentError: '无法确认上次查看的片段。', noVideo: '无视频',
  show: '查看片段', hide: '收起片段', selectAll: '全选', deselectAll: '取消全选',
  mark: '标为上次查看', recent: '上次查看', asc: '最早优先', desc: '最新优先',
  sort: order => `按${order}排序`,
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
