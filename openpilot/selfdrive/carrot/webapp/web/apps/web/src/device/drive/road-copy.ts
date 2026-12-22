const ko = {
  start: '비전 시작', stop: '영상 종료', cancel: '취소', retry: '다시 연결', takeover: '여기서 보기',
  idle: '연결 안 됨', connecting: '영상 연결 중', retrying: '다시 연결 중',
  live: '전방 영상', busy: '다른 기기에서 보고 있습니다. 여기서 보면 기존 연결이 종료됩니다.',
  refused: '카메라 서비스에 연결할 수 없습니다.', timeout: '영상 연결 시간이 초과됐습니다.',
  stalled: '영상이 멈췄습니다.', failed: '영상을 불러오지 못했습니다.', unsupported: '이 브라우저는 실시간 영상을 지원하지 않습니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  start: 'Start Vision', stop: 'Stop video', cancel: 'Cancel', retry: 'Reconnect', takeover: 'Watch here',
  idle: 'Not connected', connecting: 'Connecting', retrying: 'Reconnecting',
  live: 'Road camera', busy: 'Another device is watching. Watching here will end that connection.',
  refused: 'Camera service unavailable.', timeout: 'Video connection timed out.',
  stalled: 'Video stalled.', failed: 'Could not load video.', unsupported: 'This browser does not support live video.',
};
const zh: Labels = {
  start: '开启视觉', stop: '关闭视频', cancel: '取消', retry: '重新连接', takeover: '在此观看',
  idle: '未连接', connecting: '正在连接视频', retrying: '正在重新连接',
  live: '前方视频', busy: '另一台设备正在观看。在此观看会断开原有连接。',
  refused: '无法连接相机服务。', timeout: '视频连接超时。',
  stalled: '视频已停止。', failed: '无法加载视频。', unsupported: '此浏览器不支持实时视频。',
};
export const roadCopy = { ko, en, 'zh-Hans': zh };
