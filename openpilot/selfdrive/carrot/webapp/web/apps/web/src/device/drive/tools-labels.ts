const ko = {
  rec: 'REC', active: '화면 녹화 중', record: '녹화', recording: '녹화 중',
  elapsed: '녹화 경과 시간',
  start: '녹화 시작', stop: '녹화 중지', unavailable: '녹화 시작 (현재 상태를 알 수 없음)',
  starting: '녹화 시작 확인 중', stopping: '녹화 중지 확인 중',
  refused: '기기가 녹화 요청을 거절했습니다.',
  timeout: '기기에서 녹화 상태를 확인하지 못했습니다.',
  unknown: '녹화 요청이 전달됐는지 알 수 없습니다.',
  sample: '미리 듣기', resume: '소리 재생',
  off: '소리 꺼짐', ready: '재생 준비됨',
  waiting: '기기의 소리 신호를 기다리는 중입니다.', blocked: '브라우저에서 자동 재생을 차단했습니다.',
  unsupported: '여기서는 주행 소리를 재생할 수 없습니다.', failed: '소리를 재생하지 못했습니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  rec: 'REC', active: 'Screen recording', record: 'Record', recording: 'Recording',
  elapsed: 'Elapsed recording time',
  start: 'Start recording', stop: 'Stop recording', unavailable: 'Start recording (current status unknown)',
  starting: 'Waiting for recording to start', stopping: 'Waiting for recording to stop',
  refused: 'The device declined the recording request.',
  timeout: 'The device did not confirm the recording status in time.',
  unknown: 'Could not confirm delivery of the recording request.',
  sample: 'Play sample', resume: 'Resume sound',
  off: 'Sound off', ready: 'Ready to play',
  waiting: 'Waiting for sound data from the device.', blocked: 'The browser blocked autoplay.',
  unsupported: 'Driving sounds are unavailable here.', failed: 'Could not play sound.',
};
const zh: Labels = {
  rec: 'REC', active: '屏幕录制中', record: '录制', recording: '录制中',
  elapsed: '已录制时长',
  start: '开始录制', stop: '停止录制', unavailable: '开始录制（当前状态未知）',
  starting: '正在等待录制开始', stopping: '正在等待录制停止',
  refused: '设备拒绝了录制请求。', timeout: '设备未能及时确认录制状态。',
  unknown: '无法确认设备是否收到录制请求。',
  sample: '试听', resume: '恢复声音',
  off: '声音已关闭', ready: '可播放声音', waiting: '正在等待设备发送声音数据。',
  blocked: '浏览器已阻止自动播放。', unsupported: '此处无法播放驾驶声音。', failed: '无法播放声音。',
};
export const toolsLabels = { ko, en, 'zh-Hans': zh };
