import { createMemo } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels as systemLabels } from '../system/labels';
import type { createSystemSource } from '../system/source';
import { labels } from './labels';
import type { UpdateSource } from './source';

export type SystemSource = ReturnType<typeof createSystemSource>;

export const short = (hash: string) => hash.slice(0, 9);
export const joined = (...parts: (string | false | null | undefined)[]) => parts.filter(Boolean).join(' · ');
export const tag = (version: string) => /^\d/.test(version) ? 'v' + version : version;

/** Files on the device can move ahead of the software that was started at boot. */
export function createRunning(system: SystemSource, source: UpdateSource, locale: () => Locale) {
  return createMemo(() => {
    const info = systemLabels[locale()];
    const snapshot = system.result();
    if (typeof snapshot === 'string') return { text: snapshot === 'error' ? info.failed : info[snapshot], restart: false };
    const read = (key: 'version' | 'branch' | 'commit') =>
      snapshot.failed_fields.includes(key) ? undefined : snapshot.software[key]?.trim();
    const version = read('version');
    const branch = read('branch');
    const commit = read('commit');
    const data = source.state() === 'error' ? undefined : source.report();
    const restart = !!data && !!(
      (commit && !data.head.startsWith(commit.toLowerCase())) ||
      (branch && branch !== (data.branch ?? 'HEAD')) ||
      (version && data.version && version !== data.version)
    );
    const errors = snapshot.failed_fields.filter(key => key === 'version' || key === 'branch' || key === 'commit');
    const text = joined(version, branch, commit && short(commit), ...errors.map(key => info[key] + ' (' + info.failed + ')'));
    return { text: text || info.missing, commit, restart };
  });
}

/** One title and the few lines a driver needs. Hashes and builds stay in Advanced Git. */
export function createSummary(source: UpdateSource, restart: () => boolean, locale: () => Locale) {
  const t = () => labels[locale()];
  const working = () => source.checking() || source.change()?.outcome === 'applying';
  const version = () => {
    const value = source.report()?.version;
    return value ? t().version(tag(value)) : t().unknownVersion;
  };

  function title() {
    const change = source.change();
    if (change?.outcome === 'applying') return t().applying[change.action];
    if (source.checking()) return t().checking;
    const state = source.state();
    if (state === 'error' && source.checkFailed() && source.report()) return version();
    if (state === 'unsupported' || state === 'error' || state === 'loading') return t()[state];
    if (!source.pending()) return version();
    const next = source.report()?.target_version;
    return next && next !== source.report()?.version ? t().nextVersion(tag(next)) : t().pendingUpdate;
  }

  function result() {
    const change = source.change();
    if (!change || change.outcome === 'applying') return [];
    const lines = [change.outcome === 'applied' && restart() ? t().result.applied + ' ' + t().restart : t().result[change.outcome]];
    if (change.kept) lines.push(t().kept);
    if (change.installRecordFailed) lines.push(t().installRecordFailed);
    if (change.jobReceiptFailed) lines.push(t().jobReceiptFailed);
    return lines;
  }

  function lines() {
    if (working()) return [];
    const data = source.report();
    const text = result();
    const state = source.state();
    if (source.cancelled()) return [t().cancelled];
    if (state === 'error' && source.checkFailed()) return [t().failed];
    if (!data || state === 'error' || state === 'loading' || state === 'unsupported') return text;
    // Name what a restart applies, so it cannot be read as the new version.
    if (source.pending()) return [...text, joined(version(), restart() && t().restart), ...(state === 'diverged' ? [t().state.diverged] : [])];
    if (state === 'incomplete' && data.checked_at == null) text.push(t().uncheckedState);
    // A cached comparison cannot prove that nothing newer exists.
    else if (state !== 'available' && (state !== 'current' || (data.checked_at != null && !restart()))) text.push(t().state[state]);
    if (restart() && source.change()?.outcome !== 'applied') text.push(t().restart);
    return text;
  }

  return { title, result, lines, working };
}
export type Summary = ReturnType<typeof createSummary>;
