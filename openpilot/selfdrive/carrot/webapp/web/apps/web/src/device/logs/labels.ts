import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  tools: '로그 작업', filter: '기록 종류',
  routes: (n: number) => `${n}개 기록`,
  segments: (n: number) => `${n}개 구간`,
  segment: (n: number) => `구간 ${n}`,
  selected: (n: number) => `${n}개 선택`, segmentList: (n: number) => `구간 ${n}`,
  unsupported: '이 기기에서는 주행 기록을 볼 수 없습니다.',
  loading: '불러오는 중', retry: '다시 시도', moreRecords: (n: number) => `기록 더 보기 · ${n}개 남음`, moreSegments: '구간 더 보기',
  noRoutes: '기록이 없습니다.', noSegments: '저장된 구간이 없습니다.',
  routeError: '기록을 불러오지 못했습니다.', errorHint: '연결 상태를 확인한 뒤 다시 시도하세요.', loadingRecords: '기록을 불러오는 중…', segmentError: '구간을 불러오지 못했습니다.',
  recentError: '최근 구간을 확인하지 못했습니다.', noVideo: '영상 없음',
  show: '구간 펼치기', hide: '구간 접기', clear: '선택 해제', more: '더보기', actions: '작업 메뉴', noPreview: '미리보기 없음', noPlayable: '재생할 영상이 없습니다.',
  previewLabel: '주행 영상', selectSegment: (time: string) => `구간 ${time} 선택`, segmentActions: (time: string) => `구간 ${time} 작업 메뉴`,
  newest: '최신순', oldest: '오래된 순', newestSegment: '구간 최신순', sendCurrent: '현재 구간 전송', continuous: '다음 구간 자동 재생', skip: '다음으로 건너뛰기', selectAll: '전체 선택', deselectAll: '전체 해제',
  previous: '이전 구간', next: '다음 구간', choose: '구간 목록',
  play: '재생', videoError: '영상을 재생할 수 없습니다. 파일을 다운로드하거나 다시 시도하세요.', close: '닫기', analysis: '분석', menu: '더보기',
  pause: '일시정지', seek: '재생 위치', speed: '재생 속도', expand: '플레이어 확대', collapse: '플레이어 축소',
  playback: '영상 재생', hud: 'HUD', loadingVideo: '영상을 불러오는 중…', loadingLog: '리플레이를 불러오는 중…',
  position: (time: string, total: string) => `전체 ${total} 중 ${time}`,
  logError: '리플레이를 불러오지 못했습니다.',
  recent: '최근 재생',
};

export type Labels = typeof ko;

const en: Labels = {
  tools: 'Log actions', filter: 'Record type',
  routes: n => n === 1 ? '1 record' : `${n} records`,
  segments: n => n === 1 ? '1 segment' : `${n} segments`,
  segment: n => `Segment ${n}`, selected: n => `${n} selected`, segmentList: n => n === 1 ? '1 segment' : `${n} segments`,
  unsupported: 'Drive logs are unavailable on this device.',
  loading: 'Loading', retry: 'Retry', moreRecords: n => `Load more · ${n} remaining`, moreSegments: 'Load more segments',
  noRoutes: 'No records.', noSegments: 'No segments saved.',
  routeError: 'Could not load records.', errorHint: 'Check the connection and try again.', loadingRecords: 'Loading records…', segmentError: 'Could not load segments.',
  recentError: 'Could not confirm the last viewed segment.', noVideo: 'No video',
  show: 'Show segments', hide: 'Hide segments', clear: 'Clear selection', more: 'More actions', actions: 'Action menu', noPreview: 'No preview', noPlayable: 'No video available.',
  previewLabel: 'Drive video', selectSegment: time => `Select segment ${time}`, segmentActions: time => `Segment ${time} actions`,
  newest: 'Newest first', oldest: 'Oldest first', newestSegment: 'Newest segment first', sendCurrent: 'Send this segment', continuous: 'Autoplay next segment', skip: 'Skip to next', selectAll: 'Select all', deselectAll: 'Deselect all',
  previous: 'Previous segment', next: 'Next segment', choose: 'Segments',
  play: 'Play', videoError: 'Cannot play this recording. Download the file or try again.', close: 'Close', analysis: 'Analysis', menu: 'More actions',
  pause: 'Pause', seek: 'Playback position', speed: 'Playback speed', expand: 'Expand player', collapse: 'Restore player',
  playback: 'Video playback', hud: 'HUD', loadingVideo: 'Loading video…', loadingLog: 'Loading replay…',
  position: (time, total) => `${time} of ${total}`,
  logError: 'Could not load the replay.',
  recent: 'Last played',
};

const zh: Labels = {
  tools: '记录操作', filter: '记录类型',
  routes: n => `${n} 条记录`, segments: n => `${n} 个片段`, segment: n => `片段 ${n}`,
  selected: n => `已选 ${n} 项`, segmentList: n => `片段 ${n}`,
  unsupported: '此设备不支持查看行车记录。',
  loading: '正在加载', retry: '重试', moreRecords: n => `加载更多 · 剩余 ${n} 条`, moreSegments: '加载更多片段',
  noRoutes: '没有记录。', noSegments: '没有已保存的片段。',
  routeError: '无法加载记录。', errorHint: '请检查连接后重试。', loadingRecords: '正在加载记录…', segmentError: '无法加载片段。',
  recentError: '无法确认上次查看的片段。', noVideo: '无视频',
  show: '展开片段', hide: '收起片段', clear: '清除选择', more: '更多操作', actions: '操作菜单', noPreview: '无预览', noPlayable: '暂无可播放的视频。',
  previewLabel: '行车视频', selectSegment: time => `选择片段 ${time}`, segmentActions: time => `片段 ${time} 操作菜单`,
  newest: '最新优先', oldest: '最早优先', newestSegment: '最新片段优先', sendCurrent: '发送当前片段', continuous: '自动播放下一段', skip: '跳到下一个', selectAll: '全选', deselectAll: '取消全选',
  previous: '上一段', next: '下一段', choose: '片段列表',
  play: '播放', videoError: '无法播放此视频。请下载文件或重试。', close: '关闭', analysis: '分析', menu: '更多操作',
  pause: '暂停', seek: '播放位置', speed: '播放速度', expand: '放大播放器', collapse: '还原播放器',
  playback: '视频播放', hud: 'HUD', loadingVideo: '正在加载视频…', loadingLog: '正在加载回放…',
  position: (time, total) => `当前 ${time}，共 ${total}`,
  logError: '无法加载回放。',
  recent: '上次播放',
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
