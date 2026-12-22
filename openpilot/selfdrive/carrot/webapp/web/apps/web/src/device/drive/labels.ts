const ko = {
  waiting: '차량 신호 대기 중', disconnected: '연결 끊김', noVideo: '영상 없음', noRoute: '경로 없음',
  gear: '기어', cruise: '설정 속도', curvature: '곡률', destination: '목적지',
  temporary: '화면 구성이 이 탭에서만 유지됩니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  waiting: 'Waiting for vehicle data', disconnected: 'Disconnected', noVideo: 'No video', noRoute: 'No route',
  gear: 'Gear', cruise: 'Set speed', curvature: 'Curvature', destination: 'Destination',
  temporary: 'Layout changes apply only to this tab.',
};
const zh: Labels = {
  waiting: '等待车辆信号', disconnected: '连接已断开', noVideo: '无视频', noRoute: '无路线',
  gear: '挡位', cruise: '设定速度', curvature: '曲率', destination: '目的地',
  temporary: '屏幕布局仅在当前标签页中保留。',
};
export const driveLabels = { ko, en, 'zh-Hans': zh };
