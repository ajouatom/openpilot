import { Show } from 'solid-js';
import { Button } from '@carrot/ui';
import type { UpdateReport } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels as systemLabels } from '../system/labels';
import { joined, short, type createRunning, type SystemSource } from './describe';
import { labels } from './labels';

export function Versions(props: {
  locale: Locale; systemSource: SystemSource; running: ReturnType<typeof createRunning>;
  data?: UpdateReport; build?: string; failed: boolean;
}) {
  const t = () => labels[props.locale];
  const info = () => systemLabels[props.locale];
  const { result, retry } = props.systemSource;
  const unavailable = () => props.failed ? info().failed : t().loading;
  let runningRow!: HTMLElement;
  const checked = () => {
    const at = props.data?.checked_at;
    return at == null ? t().unchecked
      : new Date(at * 1000).toLocaleString(props.locale, { dateStyle: 'medium', timeStyle: 'short' });
  };

  return (
    <section class="system-list" aria-label={t().versions}>
      <div class="system-row device-update__details">
        <dl class="device-update__versions">
          <dt>{t().installed}</dt>
          <dd data-version="checkout" title={props.data?.head}>
            {props.data ? joined(props.data.version, props.data.branch, short(props.data.head)) : unavailable()}
          </dd>
          <dt>{t().remote}</dt>
          <dd data-version="remote" title={props.data?.target ?? undefined}>
            {props.data
              ? joined(props.data.target_version, props.data.upstream, short(props.data.target ?? '') || info().missing)
              : unavailable()}
          </dd>
          <dt>{t().started}</dt>
          <dd data-version="running" ref={runningRow} tabindex="-1" title={props.running().commit}>
            <span role="status">{props.running().text}</span>
            <Show when={result() === 'error'}>
              <Button size="sm" variant="ghost" class="device-update__system-retry" aria-label={joined(info().retry, t().started)}
                onClick={() => { runningRow.focus(); retry(); }}>{info().retry}</Button>
            </Show>
          </dd>
          <dt>{t().build}</dt>
          <dd data-version="build">{props.build || info().missing}</dd>
          <Show when={props.data}><dt>{t().checked}</dt><dd data-version="checked">{checked()}</dd></Show>
        </dl>
        <Show when={props.running().restart}>
          <p class="cw-supporting-text device-update__mismatch" role="status">{t().mismatch} {t().restart}</p>
        </Show>
      </div>
    </section>
  );
}
