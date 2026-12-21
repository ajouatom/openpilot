import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  camera: '카메라 선택', wide: '사각지대', road: '차선', widePhoto: '광각 카메라 사진', roadPhoto: '전방 카메라 사진',
  tune: '감지 설정', edit: '영역 편집', refresh: '다시 촬영', enlarge: '크게 보기', close: '닫기',
  loading: '진단 정보를 불러오는 중입니다.', capture: '사진을 불러오는 중입니다.', retry: '다시 시도',
  unavailable: '진단 서비스에 연결할 수 없습니다.', timeout: '진단 서비스 응답이 지연되고 있습니다.',
  invalid: '진단 응답을 읽을 수 없습니다.', network: '기기와의 연결을 확인하세요.',
  rejected: '진단 요청을 처리하지 못했습니다.', frame: '카메라 영상을 기다리고 있습니다.',
  left: '왼쪽', right: '오른쪽', unknown: '판단 대기', detected: '차량 감지', clear: '감지 없음',
  unset: '영역 미설정', solid: '실선', dashed: '점선', paused: '감지 꺼짐', idle: '감지 조건 대기',
  failed: '모델을 불러오지 못했습니다.', preparing: '모델 준비 중', results: '감지 결과',
  details: '처리 정보', raw: '상태 원문', count: '처리 횟수', latency: '처리 시간',
  age: '마지막 프레임', cpu: 'CPU 시간', candidates: '차선 후보', saved: '감지 설정을 저장했습니다.',
};
type Labels = typeof ko;
const en: Labels = {
  camera: 'Camera', wide: 'Blind spots', road: 'Lanes', widePhoto: 'Wide camera snapshot', roadPhoto: 'Road camera snapshot',
  tune: 'Detection settings', edit: 'Edit regions', refresh: 'Retake', enlarge: 'Enlarge', close: 'Close',
  loading: 'Loading diagnostics…', capture: 'Loading snapshot…', retry: 'Retry',
  unavailable: 'Cannot connect to the diagnostics service.', timeout: 'The diagnostics service is taking too long to respond.',
  invalid: 'Cannot read the diagnostic response.', network: 'Check the connection to the device.',
  rejected: 'The diagnostic request failed.', frame: 'Waiting for camera frames.',
  left: 'Left', right: 'Right', unknown: 'Waiting for results', detected: 'Vehicle detected', clear: 'No vehicle detected',
  unset: 'No region set', solid: 'Solid', dashed: 'Dashed', paused: 'Detection off', idle: 'Waiting for detection conditions',
  failed: 'Could not load the model.', preparing: 'Preparing model', results: 'Detection results',
  details: 'Processing details', raw: 'Raw status', count: 'Frames processed', latency: 'Processing time',
  age: 'Last frame age', cpu: 'CPU time', candidates: 'Lane candidates', saved: 'Detection settings saved.',
};
const zh: Labels = {
  camera: '选择摄像头', wide: '盲区', road: '车道线', widePhoto: '广角摄像头快照', roadPhoto: '前方摄像头快照',
  tune: '检测设置', edit: '编辑区域', refresh: '重新拍摄', enlarge: '放大查看', close: '关闭',
  loading: '正在加载诊断信息…', capture: '正在加载快照…', retry: '重试',
  unavailable: '无法连接诊断服务。', timeout: '诊断服务响应超时。', invalid: '无法读取诊断响应。',
  network: '请检查设备连接。', rejected: '诊断请求失败。', frame: '正在等待摄像头画面。',
  left: '左侧', right: '右侧', unknown: '等待结果', detected: '检测到车辆', clear: '未检测到车辆',
  unset: '未设置区域', solid: '实线', dashed: '虚线', paused: '检测已关闭', idle: '等待满足检测条件',
  failed: '模型加载失败。', preparing: '正在准备模型', results: '检测结果',
  details: '处理详情', raw: '原始状态', count: '已处理帧数', latency: '处理耗时',
  age: '距上一帧', cpu: 'CPU 时间', candidates: '候选车道线', saved: '检测设置已保存。',
};
export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
