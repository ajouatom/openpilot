const ko = {
  title: '설정 프로필', back: '목록으로', add: '추가', create: '현재 설정 저장', name: '프로필 이름',
  defaultName: '기본 프로필', defaultHint: '기본값으로 되돌릴 설정을 선택합니다.', matches: '현재 값과 일치',
  branch: '브랜치', commit: '커밋', newTab: '새 탭에서 열림',
  actions: '‘{name}’ 더보기', apply: '적용', edit: '옵션 편집', rename: '이름 변경', overwrite: '덮어쓰기', delete: '삭제',
  confirmOverwrite: '‘{name}’에 저장된 값을 현재 기기 설정으로 덮어쓸까요?',
  confirmDelete: '‘{name}’ 프로필을 삭제할까요? 현재 기기 설정은 그대로 유지됩니다.',
  duplicate: '이미 사용 중인 이름입니다. 다른 이름을 입력해 주세요.',
  limit: '프로필이 가득 찼습니다. 기존 프로필을 삭제한 후 추가해 주세요.',
  failed: '프로필을 처리하지 못했습니다. 새로고침 후 다시 시도해 주세요.',
  conflict: '설정이나 프로필이 변경되었습니다. 새로고침 후 다시 확인해 주세요.',
  invalid: '프로필 이름이나 설정값을 확인해 주세요.',
  unknown: '변경 결과를 확인할 수 없습니다. 새로고침 후 확인해 주세요.',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  title: 'Settings profiles', back: 'Back to list', add: 'Add', create: 'Save current settings', name: 'Profile name',
  defaultName: 'Default profile', defaultHint: 'Choose which settings to reset to their defaults.', matches: 'Matches current values',
  branch: 'Branch', commit: 'Commit', newTab: 'Opens in a new tab',
  actions: 'More actions for “{name}”', apply: 'Apply', edit: 'Edit options', rename: 'Rename', overwrite: 'Overwrite', delete: 'Delete',
  confirmOverwrite: 'Replace the values saved in “{name}” with the current device settings?',
  confirmDelete: 'Delete “{name}”? Your current device settings will stay the same.',
  duplicate: 'This name is already in use. Enter another name.',
  limit: 'Profile limit reached. Delete a profile before adding another.',
  failed: 'Could not complete the profile request. Refresh and try again.',
  conflict: 'Settings or profiles changed. Refresh and review the changes.',
  invalid: 'Check the profile name or settings.',
  unknown: 'Could not verify the changes. Refresh to check the result.',
};
const zh: Copy = {
  title: '设置配置文件', back: '返回列表', add: '添加', create: '保存当前设置', name: '配置文件名称',
  defaultName: '默认配置', defaultHint: '选择要恢复为默认值的设置。', matches: '与当前值一致',
  branch: '分支', commit: '提交', newTab: '在新标签页中打开',
  actions: '“{name}”的更多操作', apply: '应用', edit: '编辑选项', rename: '重命名', overwrite: '覆盖', delete: '删除',
  confirmOverwrite: '用当前设备设置覆盖“{name}”中已保存的值？',
  confirmDelete: '删除“{name}”？当前设备设置将保持不变。',
  duplicate: '此名称已被使用，请输入其他名称。',
  limit: '配置文件数量已达上限。请先删除一个配置文件再添加。',
  failed: '无法完成配置文件操作，请刷新后重试。',
  conflict: '设置或配置文件已更改，请刷新后重新确认。',
  invalid: '请检查配置文件名称或设置值。',
  unknown: '无法确认更改结果，请刷新后查看。',
};
export const profileLabels = { ko, en, 'zh-Hans': zh };
