import { createMemo, Show } from 'solid-js';
import { Button } from '@carrot/ui';
import type { UpdateReport } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels as systemLabels } from '../system/labels';
import type { createSystemSource } from '../system/source';
import { labels } from './labels';

export type SystemSource = ReturnType<typeof createSystemSource>;

export const short = (hash: string) => hash.slice(0, 9);
export const version = (...parts: (string | null | undefined)[]) => parts.filter(Boolean).join(' · ');

export function Versions(props: {
  locale: Locale; systemSource: SystemSource; data?: UpdateReport; build?: string; failed: boolean;
}) {
  const t = () => labels[props.locale];
  const info = () => systemLabels[props.locale];
  const { result, retry } = props.systemSource;
  const unavailable = () => props.failed ? info().failed : t().loading;
  let runningRow!: HTMLElement;
  const running = createMemo(() => {
    const snapshot = result();
    if (typeof snapshot === 'string') return { text: snapshot === 'error' ? info().failed : info()[snapshot] };
    const read = (key: 'version' | 'branch' | 'commit') =>
      snapshot.failed_fields.includes(key) ? undefined : snapshot.software[key]?.trim();
    const release = read('version');
    const branch = read('branch');
    const commit = read('commit');
    const data = props.data;
    const mismatch = data && (
      (commit && !data.head.startsWith(commit.toLowerCase())) ||
      (branch && branch !== (data.branch ?? 'HEAD')) ||
      (release && data.version && release !== data.version)
    );
    const errors = snapshot.failed_fields.filter(key => key === 'version' || key === 'branch' || key === 'commit');
    const text = version(release, branch, commit && short(commit),
      ...errors.map(key => info()[key] + ' (' + info().failed + ')'));
    return { text: text || info().missing, commit, mismatch };
  });

  return (
    <>
      <dl class="device-update__versions">
        <dt>{t().installed}</dt>
        <dd data-version="checkout" title={props.data?.head}>
          {props.data ? version(props.data.version, props.data.branch, short(props.data.head)) : unavailable()}
        </dd>
        <dt>{t().remote}</dt>
        <dd data-version="remote" title={props.data?.target ?? undefined}>
          {props.data
            ? version(props.data.target_version, props.data.upstream, short(props.data.target ?? '') || info().missing)
            : unavailable()}
        </dd>
        <dt>{t().running}</dt>
        <dd data-version="running" ref={runningRow} tabindex="-1" title={running().commit}>
          <span role="status">{running().text}</span>
          <Show when={result() === 'error'}>
            <Button size="sm" variant="ghost" class="device-update__system-retry" aria-label={version(info().retry, t().running)}
              onClick={() => { runningRow.focus(); retry(); }}>{info().retry}</Button>
          </Show>
        </dd>
        <dt>{t().build}</dt>
        <dd data-version="build">{props.build || info().missing}</dd>
      </dl>
      <Show when={running().mismatch}>
        <p class="cw-supporting-text device-update__mismatch" role="status">{t().mismatch}</p>
      </Show>
    </>
  );
}
