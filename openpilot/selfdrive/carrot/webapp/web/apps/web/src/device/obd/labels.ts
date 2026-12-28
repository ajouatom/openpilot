import type { Locale } from '@/shared/lib/shell-copy';

export const views = ['live', 'cells', 'ecu', 'standard', 'faults', 'modules', 'link'] as const;
export type View = typeof views[number];
export type ReadView = Extract<View, 'standard' | 'faults' | 'modules'>;

const ko = {
  live: '실시간', cells: '셀', ecu: 'ECU 데이터', standard: 'OBD 표준', faults: '고장 코드',
  modules: '모듈 정보', link: '연결', view: '진단 항목', dongle: 'OBD2 동글', select: '블루투스 설정', savedAddress: '선택한 동글 주소',
  unsupported: '이 기기에서는 OBD 진단을 지원하지 않습니다.', unselected: '블루투스에서 동글을 선택한 뒤 다시 확인하세요.',
  stale: '최근 OBD 데이터가 없습니다. 시동과 블루투스 설정의 수집 스위치를 확인하세요.', disconnected: '동글이 연결되지 않았습니다.', connected: '연결됨',
  loading: '상태 확인 중', pause: '일시 정지', resume: '계속',
  error: 'OBD 상태를 확인하지 못했습니다.', retry: '다시 시도', watchError: 'ECU 감시를 시작하지 못했습니다.',
  noWatch: '이 기기에서는 ECU를 감시할 수 없습니다.', noRead: '이 기기에서는 진단 요청을 보낼 수 없습니다.',
  profile: '차량 유형', unknownProfile: '확인 안 됨', ev: '전기차', ice: '내연기관', empty: '측정값을 기다리고 있습니다.',
  noCells: '전기차 유형에서만 셀 데이터를 확인할 수 있습니다.', cell: '셀', module: '모듈',
  count: '측정된 셀', mean: '평균 전압', min: '최저 전압', max: '최고 전압', spread: '최대 편차',
  health: '건강 상태', temperature: '온도', all: '전체', temperatures: '온도 센서', age: '초 전',
  read: '조회', full: '모든 식별 정보 조회',
  cancel: '취소', clear: '결과 지우기', reading: '조회 중', done: '조회 완료',
  timeout: '응답 시간이 초과되었습니다.', requestError: '진단 응답을 받지 못했습니다.',
  clearFaults: '고장코드 지우기', clearHint: '고장코드 지우기는 P단 정차에서만 됩니다.', response: '응답', cleared: '지움 완료', backup: '백업',
  clearWarning: '고장의 원인이 사라지는 게 아닙니다. 기록만 지웁니다. P단 정차 상태에서만 됩니다.',
  clearBackup: '지우기 전에 목록을 기기에 백업합니다.', clearRefused: 'P단 정차 상태에서만 지울 수 있습니다.',
  none: '지원되는 항목이 없습니다.', onroad: '시동', on: '켜짐', off: '꺼짐', state: '수집 상태',
  waiting: '대기 중', radio: '블루투스 준비 중', scanning: '검색 중', connecting: '연결 중', polling: '수집 중',
  failed: '오류', lastError: '최근 오류', linkError: '연결 오류', offline: '연결 안 됨',
  hint: 'OBD2 동글을 차량에 꽂고 다른 앱의 동글 연결을 끊으세요. 블루투스 설정에서 기기를 검색한 후 OBD2 동글로 선택하세요.',
};

export type Labels = typeof ko;

const en: Labels = {
  live: 'Live', cells: 'Cells', ecu: 'ECU data', standard: 'Standard OBD', faults: 'Fault codes',
  modules: 'Module info', link: 'Connection', view: 'Diagnostic view', dongle: 'OBD2 dongle', select: 'Bluetooth setup', savedAddress: 'Selected dongle address',
  unsupported: 'OBD diagnostics are unavailable on this device.', unselected: 'Select a Bluetooth dongle to see readings.',
  stale: 'No recent OBD data. Check the ignition and the collecting switch in Bluetooth setup.', disconnected: 'Dongle disconnected.', connected: 'Connected',
  loading: 'Checking status', pause: 'Pause', resume: 'Resume',
  error: 'Could not check OBD status.', retry: 'Retry', watchError: 'Could not monitor this ECU.',
  noWatch: 'ECU monitoring is unavailable on this device.', noRead: 'Diagnostic requests are unavailable on this device.',
  profile: 'Vehicle type', unknownProfile: 'Unknown', ev: 'Electric vehicle', ice: 'Combustion engine', empty: 'Waiting for measurements.',
  noCells: 'Cell data is only available for electric vehicles.', cell: 'Cell', module: 'Module',
  count: 'Cells measured', mean: 'Average voltage', min: 'Minimum voltage', max: 'Maximum voltage', spread: 'Maximum spread',
  health: 'State of health', temperature: 'Temperature', all: 'All', temperatures: 'Temperature sensors', age: 's ago',
  read: 'Read', full: 'Read all identification fields',
  cancel: 'Cancel', clear: 'Clear results', reading: 'Reading', done: 'Read complete',
  timeout: 'The request timed out.', requestError: 'Could not get a diagnostic response.',
  clearFaults: 'Clear fault codes', clearHint: 'Fault codes can be cleared only while stopped in P.', response: 'Response', cleared: 'Cleared', backup: 'Backup',
  clearWarning: 'This does not remove the cause of a fault. Only the record is cleared, and only while stopped in P.',
  clearBackup: 'The list is saved on the device before it is cleared.',
  clearRefused: 'Not cleared. Stop the car in P and make sure the codes can be read, then try again.',
  none: 'No supported items.', onroad: 'Ignition', on: 'On', off: 'Off', state: 'Collection status',
  waiting: 'Waiting', radio: 'Starting Bluetooth', scanning: 'Scanning', connecting: 'Connecting', polling: 'Collecting data',
  failed: 'Error', lastError: 'Last error', linkError: 'Connection error', offline: 'Disconnected',
  hint: 'Plug in the dongle and disconnect other apps using it. Scan in Bluetooth settings and select it as the OBD2 dongle.',
};

const zh: Labels = {
  live: '实时', cells: '电芯', ecu: 'ECU 数据', standard: 'OBD 标准', faults: '故障码',
  modules: '模块信息', link: '连接', view: '诊断项目', dongle: 'OBD2 适配器', select: '蓝牙设置', savedAddress: '所选适配器地址',
  unsupported: '此设备不支持 OBD 诊断。', unselected: '请先选择蓝牙适配器再查看数据。',
  stale: '近期没有 OBD 数据。请检查点火开关和蓝牙设置中的采集开关。', disconnected: '适配器已断开。', connected: '已连接',
  loading: '正在检查状态', pause: '暂停', resume: '继续',
  error: '无法读取 OBD 状态。', retry: '重试', watchError: '无法监测此 ECU。',
  noWatch: '此设备不支持 ECU 监测。', noRead: '此设备不支持诊断请求。',
  profile: '车辆类型', unknownProfile: '无法确认', ev: '电动车', ice: '燃油车', empty: '正在等待测量数据。',
  noCells: '仅电动车可查看电芯数据。', cell: '电芯', module: '模块',
  count: '已测电芯数', mean: '平均电压', min: '最低电压', max: '最高电压', spread: '最大压差',
  health: '健康状态', temperature: '温度', all: '全部', temperatures: '温度传感器', age: '秒前',
  read: '读取', full: '读取所有标识信息',
  cancel: '取消', clear: '清空结果', reading: '读取中', done: '读取完成',
  timeout: '请求超时。', requestError: '未收到诊断响应。',
  clearFaults: '清除故障码', clearHint: '仅可在 P 挡停车时清除故障码。', response: '响应', cleared: '已清除', backup: '备份',
  clearWarning: '这不会消除故障原因，只会清除记录，且仅可在 P 挡停车时进行。',
  clearBackup: '清除前会将列表备份到设备。', clearRefused: '未清除。请在 P 挡停车并确认可以读取故障码后重试。',
  none: '没有支持的项目。', onroad: '点火开关', on: '开启', off: '已关闭', state: '采集状态',
  waiting: '等待中', radio: '正在启动蓝牙', scanning: '正在搜索', connecting: '正在连接', polling: '正在采集',
  failed: '错误', lastError: '最近的错误', linkError: '连接错误', offline: '未连接',
  hint: '插入 OBD2 适配器并断开其他应用与它的连接。在蓝牙设置中搜索设备，并将其选为 OBD2 适配器。',
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
