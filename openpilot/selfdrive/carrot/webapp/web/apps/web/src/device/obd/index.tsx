import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button, SelectField } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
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
          <Show when={error()}>{problem =>
            <div data-obd="error" class="bt-actions">
              <span role="alert">{t()[problem()]}</span>
              <Button size="sm" variant="secondary" onClick={monitor.retry}>{t().retry}</Button>
            </div>
          }</Show>
          <Show when={!error() && !status()}><LoadingRows label={t().loading} rows={2} /></Show>
          <Show when={!error() && status() && reason()}>{key => <p role="status" data-obd={key()}>{t()[key()]}</p>}</Show>
          <div class="bt-toolbar">
            <div class="bt-field" data-obd="view">
              <span class="cw-section-label">{t().view}</span>
              <SelectField label={t().view} value={view()} options={views.map(value => ({ value, label: t()[value] }))}
                onChange={value => monitor.change(value as View)} />
            </div>
            <div class="bt-field obd-profile" data-obd="profile">
              <span class="cw-section-label">{t().profile}</span>
              <span>{profile() || t().unknownProfile}</span>
            </div>
          </div>
          <Show when={!error() && status()}>{data => <>
            <Show when={view() === 'link'}><Link status={data()} locale={props.locale} t={t()} /></Show>
            <Show when={monitor.active()}>
              <Show when={view() === 'live'}>
                <Live status={data()} locale={props.locale} t={t()} />
                <Button class="obd-pause" size="sm" onClick={() => monitor.pause(!paused())}>{paused() ? t().resume : t().pause}</Button>
              </Show>
              <Show when={view() === 'cells'}><Cells status={data()} locale={props.locale} t={t()} /></Show>
              <Show when={view() === 'ecu'}>
                <Show when={monitor.canWatch() && monitor.ecu()}
                  fallback={<p role="status">{monitor.canWatch() ? t().none : t().noWatch}</p>}>
                  <SelectField label="ECU" value={monitor.ecu()} onChange={monitor.select}
                    options={monitor.ecus().map(item => ({ value: item.ecu, label: item.ecu + ' · ' + item.name }))} />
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
