import type { Locale } from '@/shared/lib/shell-copy';

const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];

export function fileSize(bytes: number, locale: Locale) {
  let unit = 0;
  while (bytes >= 1024 && unit < units.length - 1) {
    bytes /= 1024;
    unit++;
  }
  return `${bytes.toLocaleString(locale, { maximumFractionDigits: 1 })} ${units[unit]}`;
}
