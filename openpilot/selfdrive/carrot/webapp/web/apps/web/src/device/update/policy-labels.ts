import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '자동 업데이트 설정', pull: '자동 업데이트', reboot: '업데이트 후 재부팅',
  pullHelp: '현재 브랜치에 병합 없이 적용할 수 있는 새 커밋만 자동으로 적용합니다.',
  rebootHelp: '자동 업데이트로 새 커밋이 적용된 뒤 기기를 재부팅할 시점을 선택합니다.',
  off: '재부팅 안 함', park: 'P단에서 주행 보조 해제 시', disengaged: '주행 보조 해제 또는 시동 꺼짐',
  loading: '설정을 불러오는 중입니다.', saving: '설정을 저장하는 중입니다.', saved: '설정을 저장했습니다.',
  conflict: '다른 곳에서 이 설정을 변경해 저장하지 못했습니다. 새로 불러온 값을 확인하세요.',
  readOnly: '이 서버에서는 설정을 확인만 할 수 있습니다.',
  loadError: '자동 업데이트 설정을 불러오지 못했습니다.',
  saveError: '저장 여부를 확인할 수 없습니다. 설정을 다시 불러오세요.', retry: '다시 불러오기',
};

const en: typeof ko = {
  title: 'Automatic update settings', pull: 'Automatic updates', reboot: 'Restart after update',
  pullHelp: 'Apply new commits automatically when the current branch can advance without a merge.',
  rebootHelp: 'Choose when to restart the device after an automatic update applies new commits.',
  off: 'Do not restart', park: 'In Park with assist off', disengaged: 'Assist off or ignition off',
  loading: 'Loading settings…', saving: 'Saving settings…', saved: 'Settings saved.',
  conflict: 'Your change wasn’t saved because this setting changed elsewhere. Check the latest value.',
  readOnly: 'These settings are read-only on this server.',
  loadError: 'Could not load automatic update settings.',
  saveError: 'Could not confirm the save. Reload to check the settings.', retry: 'Reload settings',
};

const zh: typeof ko = {
  title: '自动更新设置', pull: '自动更新', reboot: '更新后重启',
  pullHelp: '仅在当前分支无需合并即可更新时，自动应用新的提交。',
  rebootHelp: '选择自动应用新提交后设备重启的时机。',
  off: '不重启', park: '挂入 P 挡且驾驶辅助关闭时', disengaged: '驾驶辅助关闭或熄火时',
  loading: '正在加载设置…', saving: '正在保存设置…', saved: '设置已保存。',
  conflict: '此设置已在别处更改，本次修改未保存。请查看重新加载后的值。',
  readOnly: '此服务器仅允许查看这些设置。',
  loadError: '无法加载自动更新设置。',
  saveError: '无法确认设置是否已保存。请重新加载设置。', retry: '重新加载设置',
};

export const policyLabels = { ko, en, 'zh-Hans': zh } satisfies Record<Locale, typeof ko>;
