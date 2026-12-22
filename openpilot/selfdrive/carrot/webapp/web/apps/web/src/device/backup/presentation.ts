import type { BackupChange } from '@carrot/protocol';
import type { Locale } from '../../shared/lib/shell-copy';
import type { Labels } from './labels';
import { itemTitle } from '../settings/queries';

export function changeTitles(changes: BackupChange[], locale: Locale) {
  const titles = changes.map(row => row.label ? itemTitle(row.label, row.key, locale) : row.key);
  const counts = new Map<string, number>();
  for (const name of titles) counts.set(name, (counts.get(name) ?? 0) + 1);
  return new Map(changes.map(({ key }, i) => [key, counts.get(titles[i]) === 1 ? titles[i] : titles[i] + ' · ' + key]));
}

export function changeDescription(row: BackupChange, t: Labels) {
  return t.current + ' ' + (row.current || t.empty) + ' → ' + t.backup + ' ' + (row.value || t.empty);
}
