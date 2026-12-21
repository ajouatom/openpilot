import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  hint: '변경한 값은 이 프로필에만 저장됩니다. 기기에 반영하려면 프로필을 적용하세요.',
  search: '설정 검색', clear: koShell.clear, empty: koShell.paletteNoResults, setting: '설정 항목',
  save: '프로필 저장', changed: '변경', skipped: '제외', selectAll: '전체 선택', selected: '선택',
  apply: '선택 항목 적용', same: '적용할 변경 사항이 없습니다.', applied: '적용 완료', failed: '적용 실패',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  hint: 'Changes are saved only to this profile. Apply the profile to update the device.',
  search: 'Search settings', clear: enShell.clear, empty: enShell.paletteNoResults, setting: 'Setting',
  save: 'Save profile', changed: 'Changed', skipped: 'Skipped', selectAll: 'Select all', selected: 'Selected',
  apply: 'Apply selected', same: 'No changes to apply.', applied: 'Applied', failed: 'Failed',
};
const zh: Copy = {
  hint: '修改仅保存到此配置文件。应用配置后，设备设置才会更新。',
  search: '搜索设置', clear: zhShell.clear, empty: zhShell.paletteNoResults, setting: '设置项',
  save: '保存配置', changed: '已修改', skipped: '已跳过', selectAll: '全选', selected: '已选',
  apply: '应用所选项', same: '没有需要应用的更改。', applied: '应用成功', failed: '应用失败',
};
export const optionLabels = { ko, en, 'zh-Hans': zh };
