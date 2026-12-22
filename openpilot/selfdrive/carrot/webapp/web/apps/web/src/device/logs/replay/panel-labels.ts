import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  analysis: '분석', events: '이벤트', graphs: '그래프', sensors: '전방', advanced: '구간 정보',
  hardBrake: '급제동', hardAccel: '급가속', overAccel: '과가속', overDecel: '과감속',
  laneChange: '차선 변경', leadCutIn: '끼어들기', speedLimit: '속도 제한 구간',
  left: '왼쪽', right: '오른쪽', warning: '주의', danger: '위험',
  noEvents: '이 구간에 기록된 이벤트가 없습니다.', filter: '이벤트 필터', all: '모든 이벤트',
  jump: (event: string, time: string) => `${event} · ${time}로 이동`,
  speed: '속도', steer: '조향', gap: '차간 시간', distance: '앞차 거리',
  now: '현재', noReading: '측정값 없음', scrub: (name: string) => `${name} 그래프에서 이동`,
  object: '객체', lead: '앞차', clear: '앞차 미감지', relative: '상대 속도',
  leadSpeed: '앞차 속도', closing: '접근 시간', notClosing: '가까워지지 않음', nearest: '가장 가까운 시점',
  field: '분석할 항목', min: '최소', max: '최대', mean: '평균', length: '구간 길이',
  samples: '샘플 수', eventCount: '이벤트 수', frame: '현재 프레임', frames: '카메라 프레임 수',
  maxSpeed: '최고 속도', avgSpeed: '평균 속도',
};

export type PanelLabels = typeof ko;

const en: PanelLabels = {
  analysis: 'Analysis', events: 'Events', graphs: 'Graphs', sensors: 'Forward', advanced: 'Segment',
  hardBrake: 'Hard brake', hardAccel: 'Hard acceleration', overAccel: 'Rapid acceleration', overDecel: 'Rapid deceleration',
  laneChange: 'Lane change', leadCutIn: 'Cut-in', speedLimit: 'Speed limit zone',
  left: 'Left', right: 'Right', warning: 'Caution', danger: 'Danger',
  noEvents: 'No events recorded in this segment.', filter: 'Event filter', all: 'All events',
  jump: (event, time) => `Jump to ${event} at ${time}`,
  speed: 'Speed', steer: 'Steering', gap: 'Time gap', distance: 'Lead distance',
  now: 'Now', noReading: 'No readings', scrub: name => `Seek on ${name} graph`,
  object: 'Object', lead: 'Lead vehicle', clear: 'No lead detected', relative: 'Relative speed',
  leadSpeed: 'Lead speed', closing: 'Time to contact', notClosing: 'Not closing', nearest: 'Nearest approach',
  field: 'Signal to inspect', min: 'Min', max: 'Max', mean: 'Mean', length: 'Segment length',
  samples: 'Samples', eventCount: 'Events', frame: 'Current frame', frames: 'Camera frames',
  maxSpeed: 'Max speed', avgSpeed: 'Avg speed',
};

const zh: PanelLabels = {
  analysis: '分析', events: '事件', graphs: '图表', sensors: '前方', advanced: '片段信息',
  hardBrake: '急刹车', hardAccel: '急加速', overAccel: '过度加速', overDecel: '过度减速',
  laneChange: '变道', leadCutIn: '车辆切入', speedLimit: '限速路段',
  left: '左侧', right: '右侧', warning: '注意', danger: '危险',
  noEvents: '此片段未记录事件。', filter: '事件筛选', all: '所有事件',
  jump: (event, time) => `跳转到 ${time} 的${event}`,
  speed: '速度', steer: '转向', gap: '车距时间', distance: '前车距离',
  now: '当前', noReading: '暂无数据', scrub: name => `在${name}图表上跳转`,
  object: '目标', lead: '前车', clear: '未检测到前车', relative: '相对速度',
  leadSpeed: '前车速度', closing: '预计接触时间', notClosing: '未接近', nearest: '最近时刻',
  field: '分析信号', min: '最小', max: '最大', mean: '平均', length: '片段时长',
  samples: '采样数', eventCount: '事件数', frame: '当前帧', frames: '摄像头帧数',
  maxSpeed: '最高速度', avgSpeed: '平均速度',
};

export const panelLabels: Record<Locale, PanelLabels> = { ko, en, 'zh-Hans': zh };
