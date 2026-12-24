import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  camera: '카메라', wide: '광각', road: '전방', widePhoto: '광각 카메라', roadPhoto: '전방 카메라',
  lane: '차선 인식', bsd: '사각지대 감지', refresh: '화면 새로고침', enlarge: '화면 확대', close: '닫기',
  tasks: { lane: '차선 인식 설정', bsd: '사각지대 감지 설정', editor: '감지 영역 편집', raw: '진단 데이터 (JSON)' },
  changed: '변경됨',
  loading: '진단 정보를 불러오는 중입니다.', capture: '사진을 불러오는 중입니다.', retry: '다시 시도',
  unavailable: '진단 서비스에 연결할 수 없습니다.', timeout: '진단 서비스 응답이 지연되고 있습니다.',
  invalid: '진단 응답을 읽을 수 없습니다.', network: '기기와의 연결을 확인하세요.',
  rejected: '진단 요청을 처리하지 못했습니다.', frame: '카메라 영상을 기다리고 있습니다.',
  left: '왼쪽', right: '오른쪽', unknown: '판단 대기', detected: '감지됨', clear: '감지 없음',
  unset: '영역 미설정', solid: '실선', dashed: '점선', paused: '꺼짐', idle: '감지 조건 대기',
  failed: '모델을 불러오지 못했습니다.', preparing: '모델 준비 중', active: '사용 중',
  raw: '진단 데이터 (JSON)', copy: '복사', manual: '텍스트를 선택해 복사하세요.',
  count: '인식 시도 횟수', candidates: '후보', gate: '현재 감지 상태',
};
export type Labels = typeof ko;
const en: Labels = {
  camera: 'Camera', wide: 'Wide', road: 'Road', widePhoto: 'Wide camera', roadPhoto: 'Road camera',
  lane: 'Lane detection', bsd: 'Blind spot detection', refresh: 'Refresh image', enlarge: 'Expand image', close: 'Close',
  tasks: { lane: 'Lane settings', bsd: 'Blind spot settings', editor: 'Edit detection areas', raw: 'Diagnostic data (JSON)' },
  changed: 'Modified',
  loading: 'Loading diagnostics…', capture: 'Loading snapshot…', retry: 'Retry',
  unavailable: 'Cannot connect to the diagnostics service.', timeout: 'The diagnostics service is taking too long to respond.',
  invalid: 'Cannot read the diagnostic response.', network: 'Check the connection to the device.',
  rejected: 'The diagnostic request failed.', frame: 'Waiting for camera frames.',
  left: 'Left', right: 'Right', unknown: 'Waiting for results', detected: 'Detected', clear: 'Clear',
  unset: 'No area set', solid: 'Solid', dashed: 'Dashed', paused: 'Off', idle: 'Waiting for detection conditions',
  failed: 'Could not load the model.', preparing: 'Preparing model', active: 'Active',
  raw: 'Diagnostic data (JSON)', copy: 'Copy', manual: 'Select and copy the text.',
  count: 'Inferences', candidates: 'Candidates', gate: 'Inference condition',
};
const zh: Labels = {
  camera: '摄像头', wide: '广角', road: '前向', widePhoto: '广角摄像头', roadPhoto: '前向摄像头',
  lane: '车道线检测', bsd: '盲区检测', refresh: '刷新画面', enlarge: '放大画面', close: '关闭',
  tasks: { lane: '车道线设置', bsd: '盲区检测设置', editor: '编辑检测区域', raw: '诊断数据 (JSON)' },
  changed: '已修改',
  loading: '正在加载诊断信息…', capture: '正在加载快照…', retry: '重试',
  unavailable: '无法连接诊断服务。', timeout: '诊断服务响应超时。', invalid: '无法读取诊断响应。',
  network: '请检查设备连接。', rejected: '诊断请求失败。', frame: '正在等待摄像头画面。',
  left: '左侧', right: '右侧', unknown: '等待结果', detected: '已检测', clear: '未检测',
  unset: '未设置区域', solid: '实线', dashed: '虚线', paused: '关闭', idle: '等待满足检测条件',
  failed: '模型加载失败。', preparing: '正在准备模型', active: '使用中',
  raw: '诊断数据 (JSON)', copy: '复制', manual: '请选择并复制文本。',
  count: '推理次数', candidates: '候选', gate: '推理条件',
};
export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
