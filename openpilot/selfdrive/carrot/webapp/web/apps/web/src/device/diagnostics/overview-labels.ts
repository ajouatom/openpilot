import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  connections: '연결', checks: '진단',
  bluetooth: '블루투스 리모컨', bluetoothDetail: '기기 연결과 버튼 설정',
  assistant: 'ChatGPT 도우미', assistantDetail: '설정 질문 도우미',
  ssh: 'SSH 키', sshDetail: '원격 접속 공개 키',
  mapbox: 'Mapbox 토큰', mapboxDetail: '목적지 검색·지도 표시',
  upload: '업로드 서버', uploadDetail: '로그 전송 주소와 연결 확인',
  uploadUnsupported: '이 기기에서는 업로드 서버를 설정할 수 없습니다.',
  mount: '설치 각도', mountDetail: '기울기를 보며 기기 달기',
  obd: 'OBD 진단기', obdDetail: '고장 코드, 센서와 타이어 정보',
  shift: '가상 변속', shiftDetail: '엔진 소리, 변속 모드와 기어비',
  tmux: 'tmux 로그', tmuxDetail: 'openpilot 실행 로그를 저장하거나 보냅니다.',
  tmuxUnsupported: '이 기기에서는 tmux 로그를 볼 수 없습니다.',
  off: '꺼짐', disconnected: '연결 안 됨', connected: (n: string) => `연결 ${n}대`,
  linked: '계정 연결됨', screen: '화면 이동만 허용', pending: '연결 대기 중', expired: '세션 만료',
  keys: (n: string) => `${n}개`, configured: '설정됨', missing: '미설정',
  unknown: '확인 안 됨', unavailable: '지원 안 됨',
};

const en: typeof ko = {
  connections: 'Connections', checks: 'Diagnostics',
  bluetooth: 'Bluetooth remotes', bluetoothDetail: 'Pair devices and assign buttons',
  assistant: 'ChatGPT assistant', assistantDetail: 'Settings Q&A helper',
  ssh: 'SSH keys', sshDetail: 'Public keys for remote access',
  mapbox: 'Mapbox token', mapboxDetail: 'Destination search and maps',
  upload: 'Upload server', uploadDetail: 'Log destination and connection test',
  uploadUnsupported: 'The upload server cannot be set on this device.',
  mount: 'Mounting angle', mountDetail: 'Mount the device while watching its tilt',
  obd: 'OBD diagnostics', obdDetail: 'Fault codes, sensors and tires',
  shift: 'Virtual gear shift', shiftDetail: 'Engine sound, shift feel and gear ratios',
  tmux: 'tmux log', tmuxDetail: 'Save or send the openpilot log.',
  tmuxUnsupported: 'The tmux log is unavailable on this device.',
  off: 'Off', disconnected: 'Disconnected', connected: n => `${n} connected`,
  linked: 'Account linked', screen: 'Screen navigation only', pending: 'Waiting to connect', expired: 'Session expired',
  keys: n => n === '1' ? '1 key' : `${n} keys`, configured: 'Configured', missing: 'Not configured',
  unknown: 'Unknown', unavailable: 'Not supported',
};

const zh: typeof ko = {
  connections: '连接', checks: '诊断',
  bluetooth: '蓝牙遥控器', bluetoothDetail: '配对设备与设置按键',
  assistant: 'ChatGPT 助手', assistantDetail: '设置问答助手',
  ssh: 'SSH 密钥', sshDetail: '远程访问公钥',
  mapbox: 'Mapbox 令牌', mapboxDetail: '目的地搜索与地图显示',
  upload: '上传服务器', uploadDetail: '日志上传地址和连接测试',
  uploadUnsupported: '此设备无法设置上传服务器。',
  mount: '安装角度', mountDetail: '查看倾斜并安装设备',
  obd: 'OBD 诊断', obdDetail: '故障码、传感器和轮胎信息',
  shift: '虚拟换挡', shiftDetail: '发动机声音、换挡模式和齿比',
  tmux: 'tmux 日志', tmuxDetail: '保存或发送 openpilot 运行日志。',
  tmuxUnsupported: '此设备无法查看 tmux 日志。',
  off: '已关闭', disconnected: '未连接', connected: n => `已连接 ${n} 台`,
  linked: '已关联账号', screen: '仅可切换页面', pending: '等待连接', expired: '会话已过期',
  keys: n => `${n} 个`, configured: '已配置', missing: '未设置',
  unknown: '无法确认', unavailable: '不支持',
};

export const overviewLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
