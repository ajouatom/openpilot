import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  title: '설정 프로필', back: '프로필 관리로 돌아가기', add: '추가', create: '현재 설정 저장', name: '새 프로필 이름',
  placeholder: '예: 고속도로, 시내주행', defaultName: '기본', defaultHint: '설정을 기본값으로 되돌립니다. 시동을 끈 상태에서만 됩니다.',
  active: '적용됨', changed: '변경됨', branch: '브랜치', commit: '커밋', newTab: '새 탭에서 열림',
  actions: '{name} 프로필 더보기', apply: '적용', applyNow: '이 프로필 적용', edit: '옵션 편집', rename: '이름 변경', overwrite: '덮어쓰기', delete: '삭제',
  confirmOverwrite: '‘{name}’에 저장된 값을 현재 설정으로 덮어씁니다.',
  confirmDelete: '‘{name}’ 프로필을 삭제합니다. 현재 설정은 그대로 유지됩니다.',
  duplicate: '이미 사용 중인 이름입니다. 다른 이름을 입력하세요.',
  limit: '프로필이 가득 찼습니다. 기존 프로필을 삭제한 후 추가해 주세요.',
  failed: '프로필을 처리하지 못했습니다. 새로고침 후 다시 시도해 주세요.',
  conflict: '설정이나 프로필이 변경되었습니다. 새로고침 후 다시 확인해 주세요.',
  invalid: '프로필 이름이나 설정값을 확인해 주세요.',
  unknown: '변경 결과를 확인할 수 없습니다. 새로고침 후 확인해 주세요.',
  saved: '프로필 "{name}" 저장됨', renamed: '프로필 이름을 "{name}"으로 변경함', deleted: '프로필 "{name}" 삭제됨',
  applied: '프로필 "{name}" 적용됨 ({count}개 변경)',
  applyConfirm: '‘{name}’을 적용하면 설정 {count}개가 바뀝니다. 저장하지 않은 변경 사항은 사라집니다.',
  same: '프로필 "{name}"과 현재 설정이 같습니다', selectAll: '모든 변경 선택', selected: '선택 {selected} / {total}', retry: '다시 시도',
  partial: '{count}개 항목 적용 완료', applyFailed: '{count}개 적용 실패. 실패한 항목만 다시 시도할 수 있습니다.',
  skipped: '현재 기기에서 적용할 수 없는 항목 {count}개 제외', historyFailed: '프로필 적용 기록을 저장하지 못했습니다.',
  hint: '이 화면에서 바꾼 값은 현재 기기 설정이 아니라 이 프로필에만 저장됩니다.',
  search: '이 프로필 내 설정 검색', clear: koShell.clear, noResults: koShell.paletteNoResults,
  all: '전체', emptyChanged: '기본값과 다른 항목이 없습니다. “전체” 탭에서 원하는 설정을 수정하세요.',
  missing: '이 프로필을 찾을 수 없습니다.',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  title: 'Setting Profiles', back: 'Back to profiles', add: 'Add', create: 'Save current', name: 'New profile name',
  placeholder: 'e.g. Highway, City', defaultName: 'Default', defaultHint: 'Restore the default settings. Only with the car off.',
  active: 'Active', changed: 'Modified', branch: 'Branch', commit: 'Commit', newTab: 'Opens in a new tab',
  actions: 'More actions for {name}', apply: 'Apply', applyNow: 'Apply profile', edit: 'Edit options', rename: 'Rename', overwrite: 'Update', delete: 'Delete',
  confirmOverwrite: 'Replace the values saved in “{name}” with your current settings?',
  confirmDelete: 'Delete “{name}”? Your current settings will stay the same.',
  duplicate: 'This name is in use. Enter a different name.',
  limit: 'Profile limit reached. Delete a profile before adding another.',
  failed: 'Could not complete the profile request. Refresh and try again.',
  conflict: 'Settings or profiles changed. Refresh and review the changes.',
  invalid: 'Check the profile name or settings.',
  unknown: 'Could not verify the changes. Refresh to check the result.',
  saved: 'Profile "{name}" saved', renamed: 'Renamed profile to "{name}"', deleted: 'Profile "{name}" deleted',
  applied: 'Applied "{name}" ({count} changed)',
  applyConfirm: 'Applying “{name}” changes {count} settings. Unsaved changes will be lost.',
  same: 'Current settings already match "{name}"', selectAll: 'Select all changes', selected: 'Selected {selected} of {total}', retry: 'Try again',
  partial: 'Applied {count} changes', applyFailed: 'Could not apply {count} settings. Retry the failed items.',
  skipped: 'Excluded {count} unavailable settings', historyFailed: 'Couldn’t save the profile change history.',
  hint: 'Changes here are saved to this profile only until you apply it.',
  search: 'Filter settings in this profile', clear: enShell.clear, noResults: enShell.paletteNoResults,
  all: 'All', emptyChanged: 'No settings differ from defaults. Switch to "All" to edit any setting.',
  missing: 'This profile is not available.',
};
const zh: Copy = {
  title: '设置配置文件', back: '返回配置文件管理', add: '添加', create: '保存当前设置', name: '新配置文件名称',
  placeholder: '例如：高速、市区', defaultName: '默认', defaultHint: '将设置恢复为默认值。仅限熄火后。',
  active: '已应用', changed: '已修改', branch: '分支', commit: '提交', newTab: '在新标签页中打开',
  actions: '{name} 的更多操作', apply: '应用', applyNow: '应用此配置', edit: '编辑选项', rename: '重命名', overwrite: '覆盖', delete: '删除',
  confirmOverwrite: '用当前设置覆盖“{name}”中已保存的值？',
  confirmDelete: '删除“{name}”配置文件？当前设置将保持不变。',
  duplicate: '此名称已被使用，请输入其他名称。',
  limit: '配置文件数量已达上限。请先删除一个配置文件再添加。',
  failed: '无法完成配置文件操作，请刷新后重试。',
  conflict: '设置或配置文件已更改，请刷新后重新确认。',
  invalid: '请检查配置文件名称或设置值。',
  unknown: '无法确认更改结果，请刷新后查看。',
  saved: '已保存配置文件 "{name}"', renamed: '已将配置文件重命名为 "{name}"', deleted: '已删除配置文件 "{name}"',
  applied: '已应用 "{name}"（更改 {count} 项）',
  applyConfirm: '应用“{name}”将更改 {count} 项设置。未保存的更改将丢失。',
  same: '当前设置与 "{name}" 相同', selectAll: '全选更改', selected: '已选 {selected} / {total}', retry: '重试',
  partial: '已应用 {count} 项', applyFailed: '{count} 项应用失败，可重试失败项。',
  skipped: '已排除当前设备不支持的 {count} 项', historyFailed: '无法保存配置应用记录。',
  hint: '此处的修改仅保存到该配置文件，应用后才会生效。',
  search: '搜索此配置文件中的设置', clear: zhShell.clear, noResults: zhShell.paletteNoResults,
  all: '全部', emptyChanged: '没有与默认值不同的项目。请切换到“全部”进行修改。',
  missing: '找不到此配置文件。',
};
export const profileLabels = { ko, en, 'zh-Hans': zh };

export const builtin = '__default';

export function profileName(profile: { id: string; name: string }, locale: keyof typeof profileLabels) {
  return profile.id === builtin ? profileLabels[locale].defaultName : profile.name;
}
