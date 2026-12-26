import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '주행 요약', unavailable: '이 주행에 요약할 기록이 없습니다.', error: '주행 요약을 불러오지 못했습니다.',
  progress: (done: number, total: number) => `주행 분석 중 · ${done}/${total}개 구간`,
  partial: (done: number, total: number) => `전체 ${total}개 중 기록이 있는 ${done}개 구간만 반영했습니다.`,
  duration: '주행 시간', distance: '주행 거리', automatic: '자동 주행', manual: '수동 주행',
  actions: '주행 및 운전자 개입', active: '제어 활성 시간', pedals: '수동 가속 · 제동',
  overrides: '조향 개입', disengagements: '제어 해제', stops: '정차', corners: '급회전',
  lateral: '최대 횡가속도', warnings: '경고', noEvents: '이 주행에 기록된 이벤트가 없습니다.',
  limited: (shown: number, total: number) => `전체 ${total}건 중 ${shown}건의 상세 정보를 표시합니다.`,
};

const en: typeof ko = {
  title: 'Drive summary', unavailable: 'No data available for this drive.', error: 'Could not load the drive summary.',
  progress: (done, total) => `Analyzing drive · ${done}/${total} ${total === 1 ? 'segment' : 'segments'}`,
  partial: (done, total) => `Includes ${done} of ${total} segments with available data.`,
  duration: 'Drive time', distance: 'Distance', automatic: 'Assisted driving', manual: 'Manual driving',
  actions: 'Driving and interventions', active: 'Active control', pedals: 'Manual throttle · brake',
  overrides: 'Steering overrides', disengagements: 'Disengagements', stops: 'Stops', corners: 'Hard turns',
  lateral: 'Peak lateral acceleration', warnings: 'Warnings', noEvents: 'No events recorded on this drive.',
  limited: (shown, total) => `Showing details for ${shown} of ${total} events.`,
};

const zh: typeof ko = {
  title: '驾驶摘要', unavailable: '本次行驶没有可汇总的数据。', error: '无法加载驾驶摘要。',
  progress: (done, total) => `正在分析行程 · ${done}/${total} 个片段`,
  partial: (done, total) => `共 ${total} 个片段，仅统计有数据的 ${done} 个片段。`,
  duration: '行驶时间', distance: '行驶距离', automatic: '辅助驾驶', manual: '手动驾驶',
  actions: '驾驶与干预', active: '实际控制时间', pedals: '手动加速 · 制动',
  overrides: '转向干预', disengagements: '退出辅助驾驶', stops: '停车', corners: '急转弯',
  lateral: '最大横向加速度', warnings: '警告', noEvents: '本次行驶未记录事件。',
  limited: (shown, total) => `共 ${total} 个事件，显示其中 ${shown} 个的详细信息。`,
};

export const tripLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
