const ko = {
  title: '사각지대 영역 편집', close: '닫기', image: '광각 카메라 화면', side: '편집할 쪽', left: '왼쪽', right: '오른쪽',
  hint: '화면을 눌러 점을 추가하고 끌어서 옮기세요. 한쪽에 점을 3~64개 찍으면 저장할 수 있습니다.',
  point: '편집할 점', step: '이동 간격', moveLeft: '왼쪽으로 이동', moveRight: '오른쪽으로 이동',
  moveUp: '위로 이동', moveDown: '아래로 이동', add: '점 추가', remove: '점 삭제', undo: '실행 취소',
  reset: '기본값 복원', confirm: '저장한 영역을 삭제하고 기본값으로 되돌릴까요? 편집 중인 내용도 사라집니다.',
  discard: '저장하지 않은 변경 사항을 버릴까요?', leave: '버리기', delete: '삭제', cancel: '취소', save: '저장', retry: '다시 시도',
  loading: '영역 불러오는 중', saving: '저장 중', restoring: '기본값 복원 중', saved: '영역을 저장했습니다.',
  restored: '기본값을 복원했습니다.', dirty: '저장하지 않은 변경 사항이 있습니다.',
  minimum: '각 영역에 점을 3개 이상 찍거나 해당 영역의 점을 모두 지우세요.',
  empty: '저장하려면 한쪽에 점을 3개 이상 찍으세요.', maximum: '한쪽에 점을 64개까지 찍을 수 있습니다.',
  frame: '광각 화면을 열 수 없습니다. 창을 닫고 화면을 새로고침하세요.', unavailable: '진단 서버에 연결할 수 없습니다.',
  timeout: '진단 서버의 응답이 늦어지고 있습니다.', invalid: '영역 데이터를 확인할 수 없습니다.',
  rejected: '진단 서버가 요청을 거부했습니다.', network: '연결이 끊겼습니다. 네트워크를 확인하세요.',
};

const en: typeof ko = {
  title: 'Edit blind spots', close: 'Close', image: 'Wide camera snapshot', side: 'Side to edit', left: 'Left', right: 'Right',
  hint: 'Tap to add points and drag to move them. Mark 3–64 points on at least one side.',
  point: 'Point to edit', step: 'Move by', moveLeft: 'Move left', moveRight: 'Move right', moveUp: 'Move up', moveDown: 'Move down',
  add: 'Add point', remove: 'Remove point', undo: 'Undo', reset: 'Restore defaults',
  confirm: 'Delete saved regions and restore defaults? This also discards your edits.',
  discard: 'Discard unsaved changes?', leave: 'Discard', delete: 'Delete', cancel: 'Cancel', save: 'Save', retry: 'Retry',
  loading: 'Loading regions', saving: 'Saving', restoring: 'Restoring defaults', saved: 'Regions saved.',
  restored: 'Defaults restored.', dirty: 'Unsaved changes.', minimum: 'Use at least 3 points per region or remove all points on that side.',
  empty: 'Mark at least 3 points on one side to save.', maximum: 'You can add up to 64 points per side.',
  frame: 'Could not open the wide camera image. Close this window and refresh the image.',
  unavailable: 'Cannot reach the diagnostics server.', timeout: 'The diagnostics server timed out.',
  invalid: 'Could not verify the region data.', rejected: 'The diagnostics server rejected the request.',
  network: 'Connection lost. Check your network.',
};

const zh: typeof ko = {
  title: '编辑盲区', close: '关闭', image: '广角摄像头画面', side: '选择编辑侧', left: '左侧', right: '右侧',
  hint: '点击画面添加点，拖动可调整位置。至少标注一侧，每侧需要 3 到 64 个点。',
  point: '选择要编辑的点', step: '移动步长', moveLeft: '向左移动', moveRight: '向右移动', moveUp: '向上移动', moveDown: '向下移动',
  add: '添加点', remove: '删除点', undo: '撤销', reset: '恢复默认值', confirm: '删除已保存的区域并恢复默认值？这也会放弃当前编辑。',
  discard: '放弃未保存的更改？', leave: '放弃', delete: '删除', cancel: '取消', save: '保存', retry: '重试',
  loading: '正在加载区域', saving: '正在保存', restoring: '正在恢复默认值', saved: '已保存区域。', restored: '已恢复默认值。',
  dirty: '有未保存的更改。', minimum: '每个区域至少需要 3 个点，也可以移除该侧所有点。',
  empty: '至少在一侧标注 3 个点才能保存。', maximum: '每侧最多可以添加 64 个点。',
  frame: '无法打开广角画面。请关闭窗口并刷新画面。', unavailable: '无法连接诊断服务器。', timeout: '诊断服务器响应超时。',
  invalid: '无法验证区域数据。', rejected: '诊断服务器拒绝了请求。', network: '连接已断开，请检查网络。',
};

export const labels = { ko, en, 'zh-Hans': zh };
