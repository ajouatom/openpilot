const ko = {
  start: '비전 시작', stop: '비전 중지', cancel: '취소', retry: '다시 시도', takeover: '여기서 보기',
  idle: '연결 안 됨', connecting: '연결 중…', retrying: '다시 연결 중…',
  hint: '카메라 스트림이나 주행 데이터를 확인한 뒤 다시 시도하세요.',
  normal: '표시 모드: 기본', fit: '표시 모드: 화면에 맞춤', crop: '표시 모드: 화면 채우기',
  live: '전방 영상', busy: '다른 기기에서 보고 있습니다. 여기서 보면 기존 연결이 종료됩니다.',
  refused: '카메라 서비스에 연결할 수 없습니다.', timeout: '영상 연결 시간이 초과됐습니다.',
  starting: '카메라를 준비하는 중…', noCamera: '카메라 영상이 오지 않습니다.', noCameraHint: '영상이 오면 자동으로 이어집니다.',
  onroad: '시동이 켜져 있습니다.', offroad: '시동이 꺼져 있습니다.', offroadHint: '시동을 켜면 자동으로 연결됩니다.',
  disabled: '당근비전이 꺼져 있습니다.', disabledHint: '설정에서 ‘Carrot Vision 사용’을 켜면 자동으로 연결됩니다.',
  stalled: '영상이 멈췄습니다.', failed: '영상을 불러오지 못했습니다.', unsupported: '이 브라우저는 실시간 영상을 지원하지 않습니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  start: 'Start Vision', stop: 'Stop Vision', cancel: 'Cancel', retry: 'Try again', takeover: 'Watch here',
  idle: 'Not connected', connecting: 'Connecting…', retrying: 'Reconnecting…',
  hint: 'Check the camera stream or drive data, then try again.',
  normal: 'Display mode: Default', fit: 'Display mode: Fit to screen', crop: 'Display mode: Fill screen',
  live: 'Road camera', busy: 'Another device is watching. Watching here will end that connection.',
  refused: 'Camera service unavailable.', timeout: 'Video connection timed out.',
  starting: 'Preparing the camera…', noCamera: 'No camera picture is arriving.', noCameraHint: 'The video continues by itself once pictures arrive.',
  onroad: 'The ignition is on.', offroad: 'The ignition is off.', offroadHint: 'The video starts by itself with the ignition.',
  disabled: 'Carrot Vision is off.', disabledHint: 'Turn on “Enable Carrot Vision” in the settings. The video then starts by itself.',
  stalled: 'Video stalled.', failed: 'Could not load video.', unsupported: 'This browser does not support live video.',
};
const zh: Labels = {
  start: '启动视觉', stop: '停止视觉', cancel: '取消', retry: '重试', takeover: '在此观看',
  idle: '未连接', connecting: '正在连接…', retrying: '正在重新连接…',
  hint: '请检查摄像头画面或驾驶数据后重试。',
  normal: '显示模式：默认', fit: '显示模式：适应屏幕', crop: '显示模式：填满屏幕',
  live: '前方视频', busy: '另一台设备正在观看。在此观看会断开原有连接。',
  refused: '无法连接相机服务。', timeout: '视频连接超时。',
  starting: '正在准备摄像头…', noCamera: '没有收到摄像头画面。', noCameraHint: '收到画面后会自动继续。',
  onroad: '车辆已启动。', offroad: '车辆未启动。', offroadHint: '启动车辆后会自动连接。',
  disabled: 'Carrot Vision 已关闭。', disabledHint: '在设置中打开“启用 Carrot Vision”后会自动连接。',
  stalled: '视频已停止。', failed: '无法加载视频。', unsupported: '此浏览器不支持实时视频。',
};
/** One name in every language, as in the empty state of the other panes. */
export const visionName = 'Vision';
export const roadCopy = { ko, en, 'zh-Hans': zh };
