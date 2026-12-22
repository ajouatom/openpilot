import type { Locale } from '../../shared/lib/shell-copy';

const ko = {
  unsupported: '이 기기에서는 설정 백업과 미리보기를 지원하지 않습니다.',
  save: '현재 설정 백업', file: 'JSON 다운로드', qr: 'QR 코드 만들기', qrTitle: '설정 백업 QR 코드',
  generating: 'QR 코드를 만들고 있습니다.', count: '백업 항목 {n}개', png: 'PNG 다운로드', payload: 'QR 코드 텍스트',
  qrError: 'QR 코드를 만들지 못했습니다. 잠시 후 다시 시도하세요.', close: '닫기',
  compare: '백업 미리보기', hint: '백업과 현재 설정을 비교합니다. 기기 설정은 바뀌지 않습니다.',
  upload: 'JSON 파일 선택', scan: 'QR 이미지 선택', text: 'JSON 또는 QR 코드 텍스트 붙여넣기', preview: '비교하기',
  comparing: '설정을 비교하고 있습니다.', invalid: '백업을 읽을 수 없습니다. 파일이나 텍스트가 온전한지 확인하세요.',
  imageError: 'QR 코드를 읽을 수 없습니다. 코드 전체가 보이는 PNG, JPG 또는 WebP 이미지를 선택하세요.',
  tooLarge: '백업 데이터가 너무 큽니다. 1 MiB 이하의 파일이나 텍스트를 사용하세요.',
  failed: '현재 설정을 확인하지 못했습니다. 기기 연결을 확인하고 다시 시도하세요.',
  summary: '다름 {changed}개, 같음 {same}개, 건너뜀 {skipped}개', skipped: '건너뛴 항목',
  key: '항목', current: '현재 값', backup: '백업 값', empty: '빈 값',
  restoreHint: '백업과 현재 설정을 비교한 뒤 복원할 항목을 선택하세요.',
  previous: '마지막 복원 이전 값 보기', noPrevious: '기기에 저장된 복원 전 값이 없습니다.',
  previousValues: '마지막 복원 이전 값', historyFailed: '복원 기록을 저장하지 못했습니다.',
  all: '전체 선택', selected: '{total}개 중 {n}개 선택', restore: '선택 항목 복원', retry: '실패 항목 재시도',
  confirm: '선택한 설정 {n}개를 복원할까요?', cancel: '취소', apply: '복원',
  replace: '선택한 항목의 현재 값을 기기에 저장한 뒤 백업 값을 적용합니다. 새로 복원할 때마다 마지막 복원 전 값만 남습니다.',
  restoring: '선택한 설정을 복원하고 있습니다.', result: '적용 {applied}개, 실패 {failed}개', failures: '실패한 항목',
  retryHint: '실패한 항목 중 현재 값이 백업과 다른 항목만 표시합니다.',
  noRetry: '실패한 항목 중 다시 적용할 수 있는 변경 사항이 없습니다.',
  conflict: '비교 후 기기 설정이 바뀌었습니다. 현재 값을 다시 확인하고 선택하세요.',
  unknown: '일부 설정은 이미 적용됐을 수 있습니다. 복원 결과를 모두 확인할 수 없어 현재 값을 다시 확인해야 합니다.',
};

export type Labels = typeof ko;
const en: Labels = {
  unsupported: 'This device doesn’t support settings backups or previews.',
  save: 'Back up current settings', file: 'Download JSON', qr: 'Create QR code', qrTitle: 'Settings backup QR code',
  generating: 'Creating QR code…', count: 'Settings in this backup: {n}', png: 'Download PNG', payload: 'QR code text',
  qrError: 'Couldn’t create the QR code. Try again later.', close: 'Close',
  compare: 'Preview a backup', hint: 'Compare a backup with your current settings. Your device settings will stay the same.',
  upload: 'Choose JSON file', scan: 'Choose QR image', text: 'Paste JSON or QR code text', preview: 'Compare',
  comparing: 'Comparing settings…', invalid: 'Couldn’t read the backup. Check that the file or text is complete.',
  imageError: 'Couldn’t read the QR code. Choose a PNG, JPG or WebP image showing the entire code.',
  tooLarge: 'Backup data is too large. Use a file or text up to 1 MiB.',
  failed: 'Couldn’t check the current settings. Check the device connection and try again.',
  summary: '{changed} different, {same} unchanged, {skipped} skipped', skipped: 'Skipped settings',
  key: 'Setting', current: 'Current', backup: 'Backup', empty: 'Empty',
  restoreHint: 'Compare the backup with your current settings, then choose what to restore.',
  previous: 'View values before last restore', noPrevious: 'The device has no saved values from a previous restore.',
  previousValues: 'Values before last restore', historyFailed: 'Couldn’t save the restore history.',
  all: 'Select all', selected: '{n} of {total} selected', restore: 'Restore selected', retry: 'Retry failed settings',
  confirm: 'Restore selected settings ({n})?', cancel: 'Cancel', apply: 'Restore',
  replace: 'The device saves the current values of the selected settings before applying the backup. Each new restore replaces the previous copy.',
  restoring: 'Restoring selected settings…', result: '{applied} applied, {failed} failed', failures: 'Failed settings',
  retryHint: 'Only failed settings that still differ from the backup are shown.',
  noRetry: 'No changes are available to retry for the failed settings.',
  conflict: 'Device settings changed after the comparison. Review the current values and select again.',
  unknown: 'Some settings may have changed. The device couldn’t confirm the full result. Review the current values before trying again.',
};

const zh: Labels = {
  unsupported: '此设备不支持设置备份和预览。',
  save: '备份当前设置', file: '下载 JSON', qr: '生成二维码', qrTitle: '设置备份二维码',
  generating: '正在生成二维码…', count: '已备份 {n} 项设置', png: '下载 PNG', payload: '二维码文本',
  qrError: '无法生成二维码。请稍后重试。', close: '关闭',
  compare: '预览备份', hint: '将备份与当前设置进行比较。设备设置不会更改。',
  upload: '选择 JSON 文件', scan: '选择二维码图片', text: '粘贴 JSON 或二维码文本', preview: '比较',
  comparing: '正在比较设置…', invalid: '无法读取备份。请检查文件或文本是否完整。',
  imageError: '无法识别二维码。请选择显示完整二维码的 PNG、JPG 或 WebP 图片。',
  tooLarge: '备份数据过大。请选择不超过 1 MiB 的文件或文本。',
  failed: '无法读取当前设置。请检查设备连接后重试。',
  summary: '不同 {changed} 项，相同 {same} 项，跳过 {skipped} 项', skipped: '已跳过的设置',
  key: '设置项', current: '当前值', backup: '备份值', empty: '空值',
  restoreHint: '将备份与当前设置进行比较，然后选择要恢复的设置。',
  previous: '查看上次恢复前的值', noPrevious: '设备上没有保存上次恢复前的值。',
  previousValues: '上次恢复前的值', historyFailed: '无法保存恢复记录。',
  all: '全选', selected: '已选 {n} 项，共 {total} 项', restore: '恢复所选设置', retry: '重试失败项',
  confirm: '要恢复所选的 {n} 项设置吗？', cancel: '取消', apply: '恢复',
  replace: '设备会先保存所选设置的当前值，再应用备份。每次新的恢复都会覆盖上次保存的值。',
  restoring: '正在恢复所选设置…', result: '已应用 {applied} 项，失败 {failed} 项', failures: '失败的设置',
  retryHint: '仅显示恢复失败且当前值仍与备份不同的设置。',
  noRetry: '失败的设置中没有可重试的更改。',
  conflict: '比较后设备设置已更改。请核对当前值并重新选择。',
  unknown: '部分设置可能已更改。无法确认全部恢复结果，请核对当前值后再试。',
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };

// During setup, confirming a comparison only saves a draft for the review step.
const setupKo = {
  formats: 'JSON 백업 파일 또는 QR 이미지(PNG, JPG, WebP)',
  confirm: '선택 확정', confirmSame: '현재 설정 유지', confirmed: '복원할 항목 {n}개를 선택했습니다.', retry: '다시 비교',
  noValues: '복원할 수 있는 설정이 없습니다. 다른 백업을 선택하세요.',
  readOnly: '현재 설정과 비교만 할 수 있습니다.',
};

export const setupLabels: Record<Locale, typeof setupKo> = {
  ko: setupKo,
  en: {
    formats: 'JSON backup or QR image (PNG, JPG, WebP)',
    confirm: 'Confirm selection', confirmSame: 'Keep current settings', confirmed: 'Settings selected for restore ({n})', retry: 'Compare again',
    noValues: 'No settings can be restored. Choose another backup.',
    readOnly: 'Only comparison is available on this device.',
  },
  'zh-Hans': {
    formats: 'JSON 备份文件或二维码图片（PNG、JPG、WebP）',
    confirm: '确认选择', confirmSame: '保留当前设置', confirmed: '已选择 {n} 项要恢复的设置。', retry: '重新比较',
    noValues: '没有可恢复的设置。请选择其他备份。',
    readOnly: '此设备仅支持比较设置。',
  },
};
