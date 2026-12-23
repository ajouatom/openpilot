import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  title: koShell.systemDeviceInfoTitle, close: koShell.close, copyAll: '전체 복사',
  copied: '기기 정보를 복사했습니다.', manual: '아래 내용을 선택해 복사하세요.',
  copyRow: (label: string, value: string) => `${label} ${value} 복사`,
  rowCopied: (label: string) => `${label} 복사됨`,
  loading: '기기 정보를 불러오는 중입니다.', error: '기기 정보를 불러올 수 없습니다.', retry: '다시 시도',
  unsupported: '이 서버에서는 기기 상태 조회를 지원하지 않습니다.',
  missing: '정보 없음', failed: '조회 실패',
  identity: '기기 식별', device_type: '기기 종류', imei: 'IMEI', dongle_id: '동글 ID',
  hardware_serial: '시리얼', position: '장착 위치',
  software: '소프트웨어', version: '현재 버전', branch: '브랜치', commit: '커밋',
  commit_date: '커밋 날짜', last_update: '최근 업데이트', model: '주행 모델', bootModel: '이번 부팅 모델',
  connectivity: '네트워크', ipv4: '로컬 IP', sim_state: 'SIM 상태', modem_version: '모뎀 버전',
  carrier: '통신사', technology: '통신 방식', 'connectivity.state': '연결 상태',
  runtime: '진단', state: '진단 데이터', uptime_seconds: '부팅 후 경과', boot_time: '부팅 시각',
  memory_usage_percent: '메모리 사용률',
  free_space_percent: '남은 저장 공간', cpu_temp_c: 'CPU 온도',
  live: '최신', invalid: '유효하지 않음', stale: '갱신 지연', unavailable: '수신되지 않음',
  uptime: (hours: number, minutes: number) => `${hours}시간 ${minutes}분`,
  seconds: (value: number) => `${value}초`,
};

export type SystemLabels = typeof ko;
const en: SystemLabels = {
  title: enShell.systemDeviceInfoTitle, close: enShell.close, copyAll: 'Copy all',
  copied: 'Device info copied.', manual: 'Select the text below and copy it manually.',
  copyRow: (label, value) => `Copy ${label} ${value}`, rowCopied: label => `${label} copied`,
  loading: 'Loading device info…', error: 'Could not load device info.', retry: 'Retry',
  unsupported: 'This server does not support device status.',
  missing: 'No data', failed: 'Read failed',
  identity: 'Device identity', device_type: 'Device type', imei: 'IMEI', dongle_id: 'Dongle ID',
  hardware_serial: 'Serial number', position: 'Mount position',
  software: 'Software', version: 'Current version', branch: 'Branch', commit: 'Commit',
  commit_date: 'Commit date', last_update: 'Last updated', model: 'Driving model', bootModel: 'Model selected at boot',
  connectivity: 'Network', ipv4: 'Local IP', sim_state: 'SIM state', modem_version: 'Modem version',
  carrier: 'Carrier', technology: 'Network type', 'connectivity.state': 'Connection status',
  runtime: 'Diagnostics', state: 'Diagnostic data', uptime_seconds: 'Uptime', boot_time: 'Boot time',
  memory_usage_percent: 'Memory usage',
  free_space_percent: 'Free storage', cpu_temp_c: 'CPU temperature',
  live: 'Up to date', invalid: 'Invalid', stale: 'Out of date', unavailable: 'Not received',
  uptime: (hours, minutes) => `${hours}h ${minutes}m`, seconds: value => `${value}s`,
};

const zh: SystemLabels = {
  title: zhShell.systemDeviceInfoTitle, close: zhShell.close, copyAll: '全部复制',
  copied: '已复制设备信息。', manual: '请选择下方文本并手动复制。',
  copyRow: (label, value) => `复制 ${label} ${value}`, rowCopied: label => `已复制${label}`,
  loading: '正在加载设备信息。', error: '无法加载设备信息。', retry: '重试',
  unsupported: '此服务器不支持查询设备状态。',
  missing: '暂无数据', failed: '读取失败',
  identity: '设备标识', device_type: '设备类型', imei: 'IMEI', dongle_id: 'Dongle ID',
  hardware_serial: '序列号', position: '安装位置',
  software: '软件', version: '当前版本', branch: '分支', commit: '提交',
  commit_date: '提交日期', last_update: '最近更新', model: '驾驶模型', bootModel: '本次启动选择的模型',
  connectivity: '网络', ipv4: '本地 IP', sim_state: 'SIM 状态', modem_version: '调制解调器版本',
  carrier: '运营商', technology: '网络类型', 'connectivity.state': '连接状态',
  runtime: '诊断', state: '诊断数据', uptime_seconds: '运行时间', boot_time: '启动时间',
  memory_usage_percent: '内存使用率',
  free_space_percent: '剩余存储空间', cpu_temp_c: 'CPU 温度',
  live: '最新', invalid: '无效', stale: '已过期', unavailable: '未收到',
  uptime: (hours, minutes) => `${hours}小时${minutes}分`, seconds: value => `${value}秒`,
};

export const labels = { ko, en, 'zh-Hans': zh };
