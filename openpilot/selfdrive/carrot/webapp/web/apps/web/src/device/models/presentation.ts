import type { ModelChoice, ModelGroup } from '@carrot/protocol';
import type { Labels } from './labels';

export const size = (n: number) => n < 1000 ? n + '\u00a0B' : n < 1e6 ? (n / 1000).toFixed(1) + '\u00a0kB' : (n / 1e6).toFixed(1) + '\u00a0MB';
export const chosen = (group: ModelGroup, id?: string | null) => group.options.find(choice => choice.id === id);
// A retired model can still be running this boot, so fall back to its identifier.
export const nameOf = (group: ModelGroup, id?: string | null) => chosen(group, id)?.name ?? id ?? undefined;
export const present = (item: ModelChoice, fresh: boolean) => item.downloaded || (fresh && !!item.jetson_bytes);

export function description(item: ModelChoice, hostOnly: boolean, t: Labels) {
  const details = [item.noo ? t.noo : t.noNav];
  if (hostOnly) details.push(t.noEgpu);
  if (item.size != null) details.push(size(item.size));
  if (item.downloaded) details.push(t.downloaded);
  else if (item.partial_bytes) details.push(t.partial);
  return details.join(' · ');
}
