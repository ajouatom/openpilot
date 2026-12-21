import { copy as settingLabels } from '../settings/labels.ts';

const ko = {
  ...settingLabels.ko,
  browserLanguage: '이 브라우저의 언어', webLanguage: '기기 웹 기본 언어',
  follow: '웹 기본값 따르기', automatic: '자동 감지',
  drive: '주행 화면과 소리', display: '영상 표시', normal: '기본', fit: '화면에 맞춤', crop: '화면 채우기',
  sound: '소리', volume: '음량', replay: '리플레이', hud: 'HUD 표시', tab: '분석 시작 탭',
  events: '이벤트', graphs: '그래프', sensors: '전방', advanced: '구간 정보',
  loadError: '웹 설정을 불러오지 못했습니다.', retry: '다시 시도',
  upload: '전송 주소', stored: '저장된 주소 있음', none: '저장된 주소 없음', reset: '주소 지우기', confirm: '저장한 전송 주소를 지울까요?',
  resetHelp: '이전 버전에서 저장한 주소도 지워집니다.', cleared: '저장한 주소를 지웠습니다.',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  ...settingLabels.en,
  browserLanguage: 'Language in this browser', webLanguage: 'Default web language on device',
  follow: 'Use web default', automatic: 'Detect automatically',
  drive: 'Driving display and sound', display: 'Video display', normal: 'Default', fit: 'Fit to screen', crop: 'Fill screen',
  sound: 'Sound', volume: 'Volume', replay: 'Replay', hud: 'Show HUD', tab: 'Initial analysis tab',
  events: 'Events', graphs: 'Graphs', sensors: 'Front view', advanced: 'Segment details',
  loadError: 'Could not load web settings.', retry: 'Try again',
  upload: 'Upload destination', stored: 'Address saved', none: 'No saved address', reset: 'Clear address', confirm: 'Remove the saved upload destination?',
  resetHelp: 'This also clears the address saved by older versions.', cleared: 'Saved address cleared.',
};
const zh: Labels = {
  ...settingLabels['zh-Hans'],
  browserLanguage: '此浏览器的语言', webLanguage: '设备网页默认语言', follow: '使用网页默认值', automatic: '自动检测',
  drive: '驾驶画面与声音', display: '视频显示', normal: '默认', fit: '适应屏幕', crop: '填满屏幕',
  sound: '声音', volume: '音量', replay: '回放', hud: '显示 HUD', tab: '默认分析选项卡',
  events: '事件', graphs: '图表', sensors: '前方', advanced: '片段详情',
  loadError: '无法加载网页设置。', retry: '重试',
  upload: '上传地址', stored: '已保存地址', none: '未保存地址', reset: '清除地址', confirm: '清除已保存的上传地址？',
  resetHelp: '旧版本保存的地址也将清除。', cleared: '已清除保存的地址。',
};
export const preferenceLabels = { ko, en, 'zh-Hans': zh };
