import { createEffect, createSignal, createUniqueId, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import '@/shared/ui/system-card';
import { SystemActionRow, SystemRowContent, type SystemRowProps } from '@/shared/ui/system-row';
import { MapboxView } from '../mapbox';
import { UploadPreference } from '../preferences';
import { SshKeysView } from '../ssh';
import { SystemInfoDialog } from '../system/SystemStatus';
import type { createSystemSource } from '../system/source';
import { DiagnosticTools } from './Tools';
import { Report } from './Report';
import { overviewLabels } from './overview-labels';
import { createStatuses } from './status';
import './depth.css';
import './overview.css';

const home = '/system/diagnostics';
type Props = {
  locale: Locale; features: Capabilities; href: string; restored: boolean;
  system: ReturnType<typeof createSystemSource>;
  navigate: (href: string, replace?: boolean) => void;
};

function LinkRow(props: SystemRowProps & { href: string }) {
  return <li><a class="system-row system-row--link" href={props.href}><SystemRowContent {...props} /></a></li>;
}

function Disclosure(props: {
  id: string; title: string; detail: string; status?: string;
  focus?: string; restored: boolean; toggle: (id: string) => void; children: JSX.Element;
}) {
  const panel = createUniqueId();
  const open = () => props.focus === props.id;
  let row: HTMLLIElement | undefined;
  // Back restores the link that left this page. Only new links and toggles move focus here.
  let restoring = props.restored;
  createEffect(open, expanded => {
    const skip = restoring;
    restoring = false;
    if (!expanded || skip) return;
    const visit = new AbortController();
    const { signal } = visit;
    const frame = requestAnimationFrame(() => {
      if (!row || document.querySelector('dialog[open]')) return;
      row.querySelector('button')?.focus({ preventScroll: true });
      // A panel grows when its data arrives. Keep it in view until the user does something.
      const growth = new ResizeObserver(() => row?.scrollIntoView({ block: 'nearest' }));
      growth.observe(row);
      signal.addEventListener('abort', () => growth.disconnect());
      for (const type of ['pointerdown', 'wheel', 'touchmove', 'keydown']) {
        window.addEventListener(type, () => visit.abort(), { signal, capture: true, passive: true });
      }
    });
    return () => {
      cancelAnimationFrame(frame);
      visit.abort();
    };
  });
  return (
    <li ref={row} data-disclosure={props.id}>
      <button type="button" class="system-row system-row--button" aria-expanded={open() ? 'true' : 'false'}
        aria-controls={open() ? panel : undefined} onClick={() => props.toggle(props.id)}>
        <SystemRowContent title={props.title} detail={props.detail} status={props.status} />
      </button>
      <Show when={open()}><div id={panel} class="diag-panel">{props.children}</div></Show>
    </li>
  );
}

export function DiagnosticsView(props: Props) {
  const t = () => overviewLabels[props.locale];
  const { values: status, report } = createStatuses(() => props.features);
  const focus = () => new URLSearchParams(props.href.split('?')[1]).get('focus') ?? undefined;
  const toggle = (id: string) => props.navigate(focus() === id ? home : home + '?focus=' + id, true);
  const [info, showInfo] = createSignal(false);
  const number = (n: number) => n.toLocaleString(props.locale);

  // Loading stays blank. A failed read is never shown as zero or disconnected.
  function read<T>(feature: Parameters<typeof supportsFeature>[1], value: T | null | undefined, format: (value: T) => string) {
    if (!supportsFeature(props.features, feature)) return t().unavailable;
    return value === undefined ? undefined : value === null ? t().unknown : format(value);
  }
  const remote = () => read('bluetooth_status', status().bluetooth,
    value => value === 'off' ? t().off : value ? t().connected(number(value)) : t().disconnected);
  const account = () => read('assistant_connection', status().assistant, value => t()[value]);
  const keys = () => read('read_ssh_keys', status().ssh, value => t().keys(number(value)));
  const mapbox = () => read('read_mapbox', status().mapbox, value => value ? t().configured : t().missing);
  const uploads = () => supportsFeature(props.features, 'read_upload_target') || supportsFeature(props.features, 'read_upload_preference');
  const row = (id: string) => ({
    id, toggle, restored: props.restored, get focus() { return focus(); },
  });

  return (
    <div class="diag-page">
      <section class="system-action-group" aria-labelledby="diag-connections">
        <h2 class="cw-section-title" id="diag-connections">{t().connections}</h2>
        <ul class="system-list">
          <LinkRow href={home + '/bluetooth'} title={t().bluetooth} detail={t().bluetoothDetail} status={remote()} />
          <LinkRow href="/navigation?from=system" title={t().destination} detail={status().destination || t().destinationDetail} />
          <LinkRow href={home + '/assistant'} title={t().assistant} detail={t().assistantDetail} status={account()} />
          <Disclosure {...row('ssh-keys')} title={t().ssh} detail={t().sshDetail} status={keys()}>
            <SshKeysView locale={props.locale} features={props.features} onChange={ssh => report({ ssh })} />
          </Disclosure>
          <Disclosure {...row('mapbox-token')} title={t().mapbox} detail={t().mapboxDetail} status={mapbox()}>
            <MapboxView locale={props.locale} features={props.features} onChange={mapbox => report({ mapbox })} />
          </Disclosure>
          <Disclosure {...row('upload')} title={t().upload} detail={t().uploadDetail}>
            <Show when={uploads()} fallback={<p role="status">{t().uploadUnsupported}</p>}>
              <UploadPreference locale={props.locale} features={props.features} />
            </Show>
          </Disclosure>
        </ul>
      </section>
      <section class="system-action-group" aria-labelledby="diag-checks">
        <h2 class="cw-section-title" id="diag-checks">{t().checks}</h2>
        <ul class="system-list">
          <LinkRow href={home + '/mount'} title={t().mount} detail={t().mountDetail} />
          <LinkRow href={home + '/obd'} title={t().obd} detail={t().obdDetail} />
          <Disclosure {...row('system-console')} title={t().console} detail={t().consoleDetail}>
            <DiagnosticTools tool="system-console" locale={props.locale} features={props.features} />
          </Disclosure>
          <Disclosure {...row('tmux-capture')} title={t().capture} detail={t().captureDetail}>
            <DiagnosticTools tool="tmux-capture" locale={props.locale} features={props.features} />
          </Disclosure>
          <Disclosure {...row('tmux-send')} title={t().send} detail={t().sendDetail}>
            <DiagnosticTools tool="tmux-send" locale={props.locale} features={props.features} />
          </Disclosure>
          <Disclosure {...row('time-sync')} title={t().clock} detail={t().clockDetail}>
            <DiagnosticTools tool="time-sync" locale={props.locale} features={props.features} />
          </Disclosure>
          <SystemActionRow title={t().info} detail={t().infoDetail} onClick={() => showInfo(true)} />
        </ul>
      </section>
      <Show when={supportsFeature(props.features, 'diagnostic_report')}>
        <Report locale={props.locale} features={props.features} />
      </Show>
      <Show when={info()}>
        <SystemInfoDialog locale={props.locale} source={props.system} close={() => showInfo(false)} />
      </Show>
    </div>
  );
}
