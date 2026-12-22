import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  public: '공개 키', secret: '비밀 키', configured: '등록됨', empty: '등록된 키 없음',
  unsupported: '이 기기는 Mapbox 키 관리를 지원하지 않습니다.', readOnly: '키를 조회만 할 수 있습니다.',
  loading: '키 상태를 불러오는 중…', loadError: '키 상태를 불러오지 못했습니다.', retry: '다시 불러오기',
  hint: '검증을 누르면 공개 키는 Mapbox에 보내고 비밀 키는 형식만 확인합니다.',
  manual: '인터넷 연결 없이도 기기에 저장할 수 있습니다.',
  check: '입력한 키 검증', checkStored: '저장된 키 검증', checking: '검증 중…',
  save: '저장', replace: '교체', saving: '저장 중…', saved: '기기에 키를 저장했습니다.',
  remove: '삭제', removing: '삭제 중…', removed: '기기에서 키를 삭제했습니다.',
  confirm: '저장된 {key}를 삭제할까요?', warning: '다시 사용하려면 키를 새로 입력해야 합니다.', cancel: '취소', close: '닫기',
  conflict: '다른 곳에서 키를 변경했습니다. 현재 상태를 확인해 주세요.',
  unknown: '변경 여부를 확인할 수 없습니다. 현재 상태를 확인해 주세요.', failed: '키를 변경하지 못했습니다.',
  valid: 'Mapbox에서 공개 키를 확인했습니다.', format_only: '비밀 키 형식이 올바릅니다. 권한은 확인하지 않았습니다.',
  missing: '검증할 키가 없습니다.', invalid: '{prefix}로 시작하는 20~2048자의 키를 입력하세요. 공백 없이 영문, 숫자, 기호만 사용할 수 있습니다.',
  rejected: 'Mapbox가 키를 거부했습니다. 키와 권한을 확인하세요.',
  rate_limited: 'Mapbox 요청 한도에 도달했습니다. 나중에 다시 검증하세요.',
  offline: 'Mapbox에 연결할 수 없습니다.', unavailable: '지금은 키를 검증할 수 없습니다.',
};

const en: typeof ko = {
  public: 'Public token', secret: 'Secret token', configured: 'Saved', empty: 'No saved token',
  unsupported: 'This device does not support Mapbox token management.', readOnly: 'Tokens are read-only.',
  loading: 'Loading token status…', loadError: 'Could not load token status.', retry: 'Reload',
  hint: 'When you check a public token, the device sends it to Mapbox. Secret tokens are checked locally for format only.',
  manual: 'You can save tokens to the device while offline.',
  check: 'Check new token', checkStored: 'Check saved token', checking: 'Checking…',
  save: 'Save', replace: 'Replace', saving: 'Saving…', saved: 'Token saved to the device.',
  remove: 'Delete', removing: 'Deleting…', removed: 'Token deleted from the device.',
  confirm: 'Delete the saved {key}?', warning: 'You’ll need to enter the token again to use it.', cancel: 'Cancel', close: 'Close',
  conflict: 'The token changed elsewhere. Check the current status.',
  unknown: 'Could not confirm the change. Check the current status.', failed: 'Could not change the token.',
  valid: 'Mapbox accepted the public token.', format_only: 'The secret token format is valid. Permissions were not checked.',
  missing: 'No token to check.', invalid: 'Enter 20–2048 visible ASCII characters starting with {prefix}, without spaces.',
  rejected: 'Mapbox rejected the token. Check the token and its permissions.',
  rate_limited: 'Mapbox request limit reached. Try again later.',
  offline: 'Could not connect to Mapbox.', unavailable: 'Token verification is currently unavailable.',
};

const zh: typeof ko = {
  public: '公开令牌', secret: '私密令牌', configured: '已保存', empty: '未保存令牌',
  unsupported: '此设备不支持管理 Mapbox 令牌。', readOnly: '令牌为只读。',
  loading: '正在加载令牌状态…', loadError: '无法加载令牌状态。', retry: '重新加载',
  hint: '验证时会将公开令牌发送至 Mapbox。私密令牌仅检查格式。', manual: '离线时也能将令牌保存到设备。',
  check: '验证新令牌', checkStored: '验证已保存的令牌', checking: '正在验证…',
  save: '保存', replace: '替换', saving: '正在保存…', saved: '令牌已保存到设备。',
  remove: '删除', removing: '正在删除…', removed: '已从设备删除令牌。',
  confirm: '删除已保存的{key}？', warning: '如需再次使用，必须重新输入令牌。', cancel: '取消', close: '关闭',
  conflict: '令牌已在其他位置更改。请查看当前状态。',
  unknown: '无法确认是否已更改。请查看当前状态。', failed: '无法更改令牌。',
  valid: 'Mapbox 已接受公开令牌。', format_only: '私密令牌格式正确。未验证权限。',
  missing: '没有可验证的令牌。', invalid: '请输入以 {prefix} 开头的 20–2048 个可见 ASCII 字符，不能包含空格。',
  rejected: 'Mapbox 拒绝了此令牌。请检查令牌及其权限。', rate_limited: '已达到 Mapbox 请求上限。请稍后重试。',
  offline: '无法连接到 Mapbox。', unavailable: '暂时无法验证令牌。',
};

export const labels = { ko, en, 'zh-Hans': zh } satisfies Record<Locale, typeof ko>;
