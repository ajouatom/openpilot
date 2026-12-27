const ko = {
  start: '비전 시작', stop: '비전 중지', cancel: '취소', reload: '새로고침',
  idle: '연결 안 됨', connecting: '연결 중…', retrying: '다시 연결 중…', live: '전방 영상',
  normal: '표시 모드: 기본', fit: '표시 모드: 화면에 맞춤', crop: '표시 모드: 화면 채우기',
  touch: '화면을 누르면 영상이 시작됩니다.', outdated: '기기의 소프트웨어가 바뀌었습니다.',
  starting: '카메라를 준비하는 중…', noCamera: '카메라 영상이 오지 않습니다.', noCameraHint: '영상이 오면 자동으로 이어집니다.',
  noEncoder: '지금은 영상을 만들 수 없습니다.', noEncoderHint: '영상이 오면 자동으로 이어집니다.',
  onroad: '시동이 켜져 있습니다.', offroad: '시동이 꺼져 있습니다.', offroadHint: '시동을 켜면 자동으로 연결됩니다.',
  disabled: '당근비전이 꺼져 있습니다.', disabledHint: '설정에서 ‘Carrot Vision 사용’을 켜면 자동으로 연결됩니다.',
  unsupported: '이 브라우저는 실시간 영상을 지원하지 않습니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  start: 'Start Vision', stop: 'Stop Vision', cancel: 'Cancel', reload: 'Reload',
  idle: 'Not connected', connecting: 'Connecting…', retrying: 'Reconnecting…', live: 'Road camera',
  normal: 'Display mode: Default', fit: 'Display mode: Fit to screen', crop: 'Display mode: Fill screen',
  touch: 'Touch the screen to start the video.', outdated: 'The device software has changed.',
  starting: 'Preparing the camera…', noCamera: 'No camera picture is arriving.', noCameraHint: 'The video continues by itself once pictures arrive.',
  noEncoder: 'Video is not available right now.', noEncoderHint: 'The video continues by itself once pictures arrive.',
  onroad: 'The ignition is on.', offroad: 'The ignition is off.', offroadHint: 'The video starts by itself with the ignition.',
  disabled: 'Carrot Vision is off.', disabledHint: 'Turn on “Enable Carrot Vision” in the settings. The video then starts by itself.',
  unsupported: 'This browser does not support live video.',
};
const zh: Labels = {
  start: '启动视觉', stop: '停止视觉', cancel: '取消', reload: '刷新',
  idle: '未连接', connecting: '正在连接…', retrying: '正在重新连接…', live: '前方视频',
  normal: '显示模式：默认', fit: '显示模式：适应屏幕', crop: '显示模式：填满屏幕',
  touch: '轻触屏幕即可开始播放视频。', outdated: '设备软件已更新。',
  starting: '正在准备摄像头…', noCamera: '没有收到摄像头画面。', noCameraHint: '收到画面后会自动继续。',
  noEncoder: '暂时无法生成视频。', noEncoderHint: '收到画面后会自动继续。',
  onroad: '车辆已启动。', offroad: '车辆未启动。', offroadHint: '启动车辆后会自动连接。',
  disabled: 'Carrot Vision 已关闭。', disabledHint: '在设置中打开“启用 Carrot Vision”后会自动连接。',
  unsupported: '此浏览器不支持实时视频。',
};
/** One name in every language, as in the empty state of the other panes. */
export const visionName = 'Vision';
export const roadCopy = { ko, en, 'zh-Hans': zh };
