import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, SelectField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels, views, type ReadView, type View } from './labels';
import { createMonitor } from './monitor';
import { Live, Cells, Link, Diagnostics } from './Values';
import { ReadPanel } from './ReadPanel';
import '../../pages/bluetooth/bluetooth.css';
import './styles.css';

export function ObdView(props: { locale: Locale; features: Capabilities }) {
  const t = () => labels[props.locale];
  const monitor = createMonitor(() => props.features);
  const { status, view, paused, error } = monitor;
  const reason = (): 'unselected' | 'stale' | 'disconnected' | undefined => !status()?.address ? 'unselected' : !status()?.running ? 'stale' : !status()?.connected ? 'disconnected' : undefined;
  const request = () => ['standard', 'faults', 'modules'].includes(view()) ? view() as ReadView : undefined;
  const profile = () => status()?.profile === 'ev' ? t().ev : status()?.profile === 'ice' ? t().ice : '';
  return (
    <div class="bt-page bt-stack obd-page" data-profile={status()?.profile}>
      <Show when={monitor.supported()} fallback={<p role="status" data-obd="unsupported">{t().unsupported}</p>}>
        <section class="bt-stack bt-panel" data-view={view()}>
          <div class="bt-actions bt-scan">
            <h2 class="cw-section-title">{status()?.dongle || t().dongle}</h2>
            <a class="cw-btn cw-btn--secondary cw-btn--sm" href="/system/diagnostics/bluetooth">{t().select}</a>
          </div>
          <div class="bt-toolbar">
            <div class="bt-field" data-obd="view">
              <span class="cw-section-label">{t().view}</span>
              <SelectField label={t().view} value={view()} options={views.map(value => ({ value, label: t()[value] }))}
                onChange={value => monitor.change(value as View)} />
            </div>
            <div class="bt-actions bt-scan">
              <Show when={profile()}><span class="cw-section-label">{t().profile} · {profile()}</span></Show>
              <Show when={monitor.active() && !error() && ['live', 'cells', 'ecu'].includes(view())}>
                <Button class="obd-pause" size="sm" onClick={() => monitor.pause(!paused())}>
                  {paused() ? t().resume : t().pause}
                </Button>
              </Show>
            </div>
          </div>
          <Show when={paused()}><p role="status">{t().paused}</p></Show>
          <Show when={error()}>{problem =>
            <div data-obd="error" class="bt-actions">
              <span role="alert">{t()[problem()]}</span>
              <Button size="sm" onClick={monitor.retry}>{t().retry}</Button>
            </div>
          }</Show>
          <Show when={!error() && !status()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
          <Show when={!error() && status()}>{data => <>
            <Show when={reason()}>{key => <p role="status" data-obd={key()}>{t()[key()]}</p>}</Show>
            <Show when={view() === 'link'}><Link status={data()} locale={props.locale} t={t()} /></Show>
            <Show when={monitor.active()}>
              <Show when={view() === 'live'}><Live status={data()} locale={props.locale} t={t()} /></Show>
              <Show when={view() === 'cells'}><Cells status={data()} locale={props.locale} t={t()} /></Show>
              <Show when={view() === 'ecu'}>
                <Show when={monitor.canWatch() && monitor.ecu()}
                  fallback={<p role="status">{monitor.canWatch() ? t().none : t().noWatch}</p>}>
                  <div class="bt-field" data-obd="ecu">
                    <span class="cw-section-label">{t().controller}</span>
                    <SelectField label={t().controller} value={monitor.ecu()} onChange={monitor.select} disabled={paused()}
                      options={monitor.ecus().map(item => ({ value: item.ecu, label: item.ecu + ' · ' + item.name }))} />
                  </div>
                  <Diagnostics ecu={monitor.ecu()} status={data()} locale={props.locale} t={t()} />
                </Show>
              </Show>
              <Show keyed when={request()}>{kind =>
                <Show when={monitor.canRead()} fallback={<p role="status">{t().noRead}</p>}>
                  <Show keyed when={monitor.visible() && [data().address, data().profile, data().mode01].join('/')}>
                    {_session => <ReadPanel view={kind} status={data()} t={t()} locale={props.locale} />}
                  </Show>
                </Show>
              }</Show>
            </Show>
          </>}</Show>
        </section>
      </Show>
    </div>
  );
}
