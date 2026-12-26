const ko = {
  title: '감지 영역 편집', close: '닫기', area: '사각지대 감지 영역', left: '왼쪽', right: '오른쪽',
  hint: '빈 곳을 눌러 점을 추가하고 점을 끌어 위치를 조정하세요.',
  point: '점 선택', step: '이동 단위', up: '위로', down: '아래로', toLeft: '왼쪽', toRight: '오른쪽',
  add: '점 추가', remove: '점 삭제', mirror: '반대편에 복사', clear: '지우기', undo: '되돌리기',
  reset: '기본 영역 복원', confirm: '양쪽 감지 영역을 기본값으로 바꾸고 저장할까요?',
  cancel: '취소', save: '저장', retry: '다시 시도',
  loading: '영역 불러오는 중', saving: '저장 중', restoring: '기본 영역 복원 중', dirty: '변경됨',
  minimum: '점이 있는 쪽에는 점이 3개 이상 필요합니다.',
  empty: '한쪽 이상에 점이 3개 이상 필요합니다.', maximum: '한쪽에 점을 64개까지 추가할 수 있습니다.',
  frame: '광각 카메라 화면을 열 수 없습니다.', unavailable: '진단 서비스에 연결할 수 없습니다.',
  timeout: '진단 서비스 응답이 지연되고 있습니다.', invalid: '감지 영역을 확인할 수 없습니다.',
  rejected: '진단 요청을 처리하지 못했습니다.', network: '기기와의 연결을 확인하세요.',
};

const en: typeof ko = {
  title: 'Edit detection areas', close: 'Close', area: 'Blind spot area', left: 'Left', right: 'Right',
  hint: 'Tap empty space to add a point or drag a point to move it.',
  point: 'Select point', step: 'Step', up: 'Up', down: 'Down', toLeft: 'Left', toRight: 'Right',
  add: 'Add point', remove: 'Delete point', mirror: 'Mirror copy', clear: 'Clear', undo: 'Undo',
  reset: 'Restore default areas', confirm: 'Restore and save the default areas on both sides?',
  cancel: 'Cancel', save: 'Save', retry: 'Retry',
  loading: 'Loading areas', saving: 'Saving', restoring: 'Restoring default areas', dirty: 'Modified',
  minimum: 'A side with points needs at least three.',
  empty: 'Set at least three points on one side.', maximum: 'You can add up to 64 points per side.',
  frame: 'Cannot open the wide camera image.', unavailable: 'Cannot connect to the diagnostics service.',
  timeout: 'The diagnostics service is taking too long to respond.', invalid: 'Cannot verify the detection areas.',
  rejected: 'The diagnostic request failed.', network: 'Check the connection to the device.',
};

const zh: typeof ko = {
  title: '编辑检测区域', close: '关闭', area: '盲区检测区域', left: '左侧', right: '右侧',
  hint: '点击空白处添加点，拖动点调整位置。',
  point: '选择点', step: '步长', up: '向上', down: '向下', toLeft: '左侧', toRight: '右侧',
  add: '添加点', remove: '删除点', mirror: '镜像复制', clear: '清除', undo: '撤销',
  reset: '恢复默认区域', confirm: '恢复并保存两侧的默认区域？',
  cancel: '取消', save: '保存', retry: '重试',
  loading: '正在加载区域', saving: '正在保存', restoring: '正在恢复默认区域', dirty: '已修改',
  minimum: '有点的一侧至少需要三个点。',
  empty: '至少一侧需要三个点。', maximum: '每侧最多可以添加 64 个点。',
  frame: '无法打开广角画面。', unavailable: '无法连接诊断服务。', timeout: '诊断服务响应超时。',
  invalid: '无法验证检测区域。', rejected: '诊断请求失败。', network: '请检查设备连接。',
};

export const labels = { ko, en, 'zh-Hans': zh };
