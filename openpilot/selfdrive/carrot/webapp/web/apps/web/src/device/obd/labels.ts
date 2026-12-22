import type { Locale } from '@/shared/lib/shell-copy';

export const views = ['live', 'cells', 'ecu', 'standard', 'faults', 'modules', 'link'] as const;
export type View = typeof views[number];
export type ReadView = Extract<View, 'standard' | 'faults' | 'modules'>;

const ko = {
  live: '실시간', cells: '배터리 셀', ecu: 'ECU 데이터', controller: '제어기 선택', standard: 'OBD 표준', faults: '고장 코드',
  modules: '모듈 정보', link: '연결', view: '진단 항목', dongle: 'OBD2 동글', select: '블루투스 설정', savedAddress: '선택한 동글 주소',
  unsupported: '이 기기에서는 OBD 진단을 지원하지 않습니다.', unselected: '블루투스 설정에서 OBD2 동글을 선택하세요.',
  stale: '최근 OBD 데이터가 없습니다.', disconnected: '동글이 연결되지 않았습니다.', connected: '연결됨',
  loading: '상태 확인 중', pause: '일시 정지', resume: '계속 보기', paused: '업데이트 일시 정지',
  error: 'OBD 상태를 확인하지 못했습니다.', retry: '다시 시도', watchError: 'ECU 감시를 시작하지 못했습니다.',
  noWatch: '이 기기에서는 ECU를 감시할 수 없습니다.', noRead: '이 기기에서는 진단 요청을 보낼 수 없습니다.',
  profile: '차량 유형', ev: '전기차', ice: '내연기관·하이브리드', empty: '측정값을 기다리고 있습니다.',
  noCells: '이 차량 유형에서는 셀 정보가 제공되지 않습니다.', cell: '셀', module: '모듈',
  count: '측정된 셀', mean: '평균 전압', min: '최저 전압', max: '최고 전압', spread: '전압 편차',
  health: '배터리 상태 (SOH)', deterioration: '열화도', temperatures: '온도 센서', age: '초 전',
  read: '조회', readAll: '전체 ECU 조회', readPids: '지원 PID와 값 조회', full: '모든 식별 정보 조회',
  cancel: '취소', clear: '결과 지우기', reading: '조회 중', cancelled: '조회 중단', done: '조회 완료',
  timeout: '응답 시간이 초과되었습니다.', requestError: '진단 응답을 받지 못했습니다.',
  faultHint: '저장된 고장 코드를 조회합니다. 코드는 지워지지 않습니다.',
  none: '지원되는 항목이 없습니다.', onroad: '시동', on: '켜짐', off: '꺼짐', state: '수집 상태',
  waiting: '대기 중', radio: '블루투스 준비 중', scanning: '검색 중', connecting: '연결 중', polling: '수집 중',
  failed: '오류', lastError: '최근 오류', linkError: '연결 오류', qps: '초당 조회 수',
  hint: 'OBD2 동글을 차량에 꽂고 다른 앱의 동글 연결을 끊으세요. 블루투스 설정에서 기기를 검색한 후 OBD2 동글로 선택하세요.',
};

export type Labels = typeof ko;

const en: Labels = {
  live: 'Live', cells: 'Battery cells', ecu: 'ECU data', controller: 'Select controller', standard: 'Standard OBD', faults: 'Fault codes',
  modules: 'Module IDs', link: 'Connection', view: 'Diagnostics', dongle: 'OBD2 adapter', select: 'Bluetooth settings', savedAddress: 'Selected adapter address',
  unsupported: 'OBD diagnostics are unavailable on this device.', unselected: 'Select an OBD2 adapter in Bluetooth settings.',
  stale: 'No recent OBD data.', disconnected: 'Adapter disconnected.', connected: 'Connected',
  loading: 'Checking status', pause: 'Pause', resume: 'Resume', paused: 'Updates paused',
  error: 'Could not check OBD status.', retry: 'Retry', watchError: 'Could not monitor this ECU.',
  noWatch: 'ECU monitoring is unavailable on this device.', noRead: 'Diagnostic requests are unavailable on this device.',
  profile: 'Vehicle type', ev: 'Electric', ice: 'Combustion or hybrid', empty: 'Waiting for measurements.',
  noCells: 'Cell data is unavailable for this vehicle type.', cell: 'Cell', module: 'Module',
  count: 'Cells measured', mean: 'Average voltage', min: 'Minimum voltage', max: 'Maximum voltage', spread: 'Voltage spread',
  health: 'Battery health (SOH)', deterioration: 'Deterioration', temperatures: 'Temperature sensors', age: 's ago',
  read: 'Read', readAll: 'Read all ECUs', readPids: 'Read supported PIDs and values', full: 'Read all identification fields',
  cancel: 'Cancel', clear: 'Clear results', reading: 'Reading', cancelled: 'Read cancelled', done: 'Read complete',
  timeout: 'The request timed out.', requestError: 'Could not get a diagnostic response.',
  faultHint: 'Reads stored fault codes without clearing them.',
  none: 'No supported items.', onroad: 'Ignition', on: 'On', off: 'Off', state: 'Collection status',
  waiting: 'Waiting', radio: 'Starting Bluetooth', scanning: 'Scanning', connecting: 'Connecting', polling: 'Collecting data',
  failed: 'Error', lastError: 'Last error', linkError: 'Connection error', qps: 'Queries per second',
  hint: 'Plug in the adapter and disconnect other apps using it. Scan in Bluetooth settings and select it as the OBD2 adapter.',
};

const zh: Labels = {
  live: '实时', cells: '电池单体', ecu: 'ECU 数据', controller: '选择控制器', standard: '标准 OBD', faults: '故障码',
  modules: '模块信息', link: '连接', view: '诊断项目', dongle: 'OBD2 适配器', select: '蓝牙设置', savedAddress: '所选适配器地址',
  unsupported: '此设备不支持 OBD 诊断。', unselected: '请在蓝牙设置中选择 OBD2 适配器。',
  stale: '近期没有 OBD 数据。', disconnected: '适配器已断开。', connected: '已连接',
  loading: '正在检查状态', pause: '暂停', resume: '继续', paused: '更新已暂停',
  error: '无法读取 OBD 状态。', retry: '重试', watchError: '无法监测此 ECU。',
  noWatch: '此设备不支持 ECU 监测。', noRead: '此设备不支持诊断请求。',
  profile: '车辆类型', ev: '电动', ice: '燃油或混合动力', empty: '正在等待测量数据。',
  noCells: '此车辆类型不提供电池单体数据。', cell: '单体', module: '模块',
  count: '已测单体数', mean: '平均电压', min: '最低电压', max: '最高电压', spread: '电压差',
  health: '电池健康度 (SOH)', deterioration: '衰减率', temperatures: '温度传感器', age: '秒前',
  read: '读取', readAll: '读取所有 ECU', readPids: '读取支持的 PID 和数值', full: '读取所有标识信息',
  cancel: '取消', clear: '清除结果', reading: '正在读取', cancelled: '已取消读取', done: '读取完成',
  timeout: '请求超时。', requestError: '未收到诊断响应。',
  faultHint: '仅读取已存储的故障码，不会清除故障码。',
  none: '没有支持的项目。', onroad: '点火开关', on: '已开启', off: '已关闭', state: '采集状态',
  waiting: '等待中', radio: '正在启动蓝牙', scanning: '正在搜索', connecting: '正在连接', polling: '正在采集',
  failed: '错误', lastError: '最近的错误', linkError: '连接错误', qps: '每秒查询次数',
  hint: '插入 OBD2 适配器并断开其他应用与它的连接。在蓝牙设置中搜索设备，并将其选为 OBD2 适配器。',
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
