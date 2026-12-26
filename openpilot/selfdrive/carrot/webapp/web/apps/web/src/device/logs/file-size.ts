import type { Locale } from '@/shared/lib/shell-copy';

const units = ['B', 'KB', 'MB', 'GB', 'TB'];

export function fileSize(bytes: number, locale: Locale) {
  let unit = 0;
  while (bytes >= 1024 && unit < units.length - 1) {
    bytes /= 1024;
    unit++;
  }
  return `${bytes.toLocaleString(locale, { minimumFractionDigits: unit ? 1 : 0, maximumFractionDigits: 1 })} ${units[unit]}`;
}
