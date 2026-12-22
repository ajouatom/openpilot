import { Show, createSignal, onSettled } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type ClockStatus } from '@carrot/protocol';
import { Button } from '@carrot/ui';
import { labels } from './labels';
import { createAction, Feedback, type PanelProps } from './shared';

const path = '/api/v1/diagnostics/clock';

function validClock(data: ClockStatus) {
  return Number.isSafeInteger(data?.epoch_ms) && data.epoch_ms >= 0
    && Number.isSafeInteger(data.threshold_sec) && data.threshold_sec >= 0
    && typeof data.time_changed === 'boolean' && typeof data.timezone_changed === 'boolean'
    && (data.failed_step === null || (!data.time_changed && (data.failed_step === 'clock'
      || (data.failed_step === 'timezone' && !data.timezone_changed))));
}

export function Clock(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const canSync = () => supportsFeature(props.features, 'sync_clock');
  const [reading, setReading] = createSignal<{ offset: number; threshold: number }>();
  const [zone, setZone] = createSignal(Intl.DateTimeFormat().resolvedOptions().timeZone || 'UTC');
  const formatOffset = (n: number) => t().seconds(n.toLocaleString(props.locale, { signDisplay: 'exceptZero' }));

  function check(sync: boolean) {
    if (action.busy() || !supportsFeature(props.features, 'read_clock') || (sync && (!canSync() || !reading()))) return;
    const timezone = Intl.DateTimeFormat().resolvedOptions().timeZone || 'UTC';
    if (sync && timezone !== zone()) {
      setZone(timezone);
      action.setResult('zoneReview');
      return;
    }
    setZone(timezone);
    setReading(undefined);
    const body = { epoch_ms: Date.now(), timezone };
    void action.run(sync ? 'syncing' : 'checking', signal => sync
      ? apiJson('post', path, { body, signal, timeoutMs: 15_000 })
      : apiJson('get', path, { signal }), data => {
      if (!validClock(data)) throw new HttpError('invalid');
      // Match the device's whole-second comparison at the synchronization threshold.
      const offset = Math.floor(data.epoch_ms / 1000) - Math.floor(body.epoch_ms / 1000);
      setReading({ offset, threshold: data.threshold_sec });
      if (!sync) return undefined;
      if (data.failed_step === 'timezone') return 'zoneFailed';
      if (data.failed_step === 'clock') return data.timezone_changed ? 'partial' : 'clockFailed';
      if (data.time_changed) return 'synced';
      return data.timezone_changed ? 'zoneOnly' : 'skipped';
    });
  }
  onSettled(() => { check(false); });

  return (
    <section class="app-prefs-group" aria-label={t().offset}>
      <dl>
        <dt>{t().zone}</dt><dd class="diag-zone">{zone()}</dd>
        <Show when={reading()}>{value => <>
          <dt>{t().offset}</dt><dd class="diag-offset">{formatOffset(value().offset)}</dd>
        </>}</Show>
      </dl>
      <Show when={canSync() && reading()}>{value =>
        <p class="cw-supporting-text">{t().threshold(value().threshold)}</p>
      }</Show>
      <div class="app-prefs-group__actions">
        <Button size="sm" class="diag-refresh" disabled={!!action.busy()} onClick={() => check(false)}>{t().refresh}</Button>
        <Show when={canSync()}>
          <Button size="sm" class="diag-sync" variant="primary" disabled={!!action.busy() || !reading()}
            onClick={() => check(true)}>{t().sync}</Button>
        </Show>
        <Show when={action.busy() === 'checking'}>
          <Button size="sm" class="diag-cancel" onClick={action.cancel}>{t().cancel}</Button>
        </Show>
      </div>
      <Feedback action={action} locale={props.locale} />
    </section>
  );
}
