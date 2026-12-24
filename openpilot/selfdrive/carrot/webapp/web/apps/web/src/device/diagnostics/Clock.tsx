import { createSignal, onSettled } from 'solid-js';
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
  const [offset, setOffset] = createSignal<number>();
  // The host cannot tell whether its time zone already matches, so a zero offset still allows the first sync.
  const [synced, setSynced] = createSignal(false);

  function check(sync: boolean) {
    if (action.busy() || !supportsFeature(props.features, 'read_clock') || (sync && !canSync())) return;
    const body = { epoch_ms: Date.now(), timezone: Intl.DateTimeFormat().resolvedOptions().timeZone || 'UTC' };
    void action.run(sync ? 'syncing' : 'checking', signal => sync
      ? apiJson('post', path, { body, signal, timeoutMs: 15_000 })
      : apiJson('get', path, { signal }), data => {
      if (!validClock(data)) throw new HttpError('invalid');
      // Match the device's whole-second comparison at the synchronization threshold.
      setOffset(Math.floor(data.epoch_ms / 1000) - Math.floor(body.epoch_ms / 1000));
      if (!sync) return undefined;
      if (data.failed_step === 'timezone') return 'zoneFailed';
      if (data.failed_step === 'clock') return data.timezone_changed ? 'partial' : 'clockFailed';
      setSynced(true);
      if (data.time_changed) return 'synced';
      return data.timezone_changed ? 'zoneOnly' : 'skipped';
    });
  }
  onSettled(() => { check(false); });

  const reading = () => {
    const seconds = offset();
    return seconds === undefined ? '' : t().offset(seconds.toLocaleString(props.locale));
  };
  return (
    <div class="diag-depth">
      <p role="status" class="cw-section-label">{reading()}</p>
      <Button size="sm" variant="secondary" disabled={!canSync() || (synced() && !offset())} onClick={() => check(true)}>{t().sync}</Button>
      <Feedback action={action} locale={props.locale} />
    </div>
  );
}
