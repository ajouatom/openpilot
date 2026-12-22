import type { Locale } from '@/shared/lib/shell-copy';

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
};

export const labels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
