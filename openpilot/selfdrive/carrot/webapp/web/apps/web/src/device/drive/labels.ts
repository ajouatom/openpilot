const ko = {
  disconnected: '연결 안 됨', noVideo: '영상 없음', closed: '이 기기에서는 아직 실시간 영상을 볼 수 없습니다.', noRoute: '경로 없음',
  gear: '기어', cruise: '설정 속도', curvature: '곡률', destination: '목적지',
  averageSpeed: '평균 속도', gap: '차간 시간',
  temporary: '화면 구성이 이 탭에서만 유지됩니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  disconnected: 'Not connected', noVideo: 'No video', closed: 'Live video is not available on this device yet.', noRoute: 'No route',
  gear: 'Gear', cruise: 'Set speed', curvature: 'Curvature', destination: 'Destination',
  averageSpeed: 'Avg speed', gap: 'Time gap',
  temporary: 'Layout changes apply only to this tab.',
};
const zh: Labels = {
  disconnected: '未连接', noVideo: '无视频', closed: '此设备暂时无法观看实时视频。', noRoute: '无路线',
  gear: '挡位', cruise: '设定速度', curvature: '曲率', destination: '目的地',
  averageSpeed: '平均速度', gap: '车距时间',
  temporary: '屏幕布局仅在当前标签页中保留。',
};
export const driveLabels = { ko, en, 'zh-Hans': zh };
