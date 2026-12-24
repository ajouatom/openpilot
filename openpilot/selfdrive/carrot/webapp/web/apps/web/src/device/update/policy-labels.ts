import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '자동 업데이트 설정', pull: '자동 업데이트', reboot: '업데이트 후 자동 재부팅',
  pullHelp: '기기가 준비되고 다른 업데이트가 끝나면 새 버전을 받습니다.',
  waiting: '자동 업데이트 대기 중', dirty: '이 기기에서 수정한 파일이 있습니다.', diverged: '이 기기에만 있는 커밋이 있습니다.',
  off: '재부팅 안 함', park: 'P단에서 재부팅', disengaged: '제어 해제 또는 오프로드 1초 후',
  loading: '설정을 불러오는 중입니다.',
  conflict: '다른 곳에서 이 설정을 변경해 저장하지 못했습니다. 새로 불러온 값을 확인하세요.',
  readOnly: '이 서버에서는 설정을 확인만 할 수 있습니다.',
  loadError: '자동 업데이트 설정을 불러오지 못했습니다.',
  saveError: '저장 여부를 확인할 수 없습니다. 설정을 다시 불러오세요.', retry: '다시 불러오기',
};

const en: typeof ko = {
  title: 'Automatic update settings', pull: 'Automatic updates', reboot: 'Restart after update',
  pullHelp: 'Download updates once the device is ready and other updates finish.',
  waiting: 'Automatic update is waiting', dirty: 'Files on this device were edited.', diverged: 'This device has its own commits.',
  off: 'Never', park: 'In Park', disengaged: 'Disengaged or offroad for 1 s',
  loading: 'Loading settings…',
  conflict: 'Your change wasn’t saved because this setting changed elsewhere. Check the latest value.',
  readOnly: 'These settings are read-only on this server.',
  loadError: 'Could not load automatic update settings.',
  saveError: 'Could not confirm the save. Reload to check the settings.', retry: 'Reload settings',
};

const zh: typeof ko = {
  title: '自动更新设置', pull: '自动更新', reboot: '更新后自动重启',
  pullHelp: '设备就绪且其他更新完成后下载新版本。',
  waiting: '自动更新等待中', dirty: '此设备上有修改过的文件。', diverged: '此设备上有仅存在于本机的提交。',
  off: '不重启', park: '挂入驻车挡时', disengaged: '解除控制或离线 1 秒后',
  loading: '正在加载设置…',
  conflict: '此设置已在别处更改，本次修改未保存。请查看重新加载后的值。',
  readOnly: '此服务器仅允许查看这些设置。',
  loadError: '无法加载自动更新设置。',
  saveError: '无法确认设置是否已保存。请重新加载设置。', retry: '重新加载设置',
};

export const policyLabels = { ko, en, 'zh-Hans': zh } satisfies Record<Locale, typeof ko>;
