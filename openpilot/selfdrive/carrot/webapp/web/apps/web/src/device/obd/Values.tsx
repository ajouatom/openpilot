import { For, Show, createMemo, createSignal } from 'solid-js';
import type { ObdStatus } from '@carrot/protocol';
import { SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { Labels } from './labels';
import { formatNumber, liveMetrics, tireMetrics, type Metric } from './numbers';
import { decodeDid } from './decoder';

type Props = { status: ObdStatus; locale: Locale; t: Labels };

function Values(props: { rows: Metric[] }) {
  return (
    <dl class="obd-values">
      <For each={props.rows} keyed={row => row.key}>{row =>
        <div data-key={row().key}>
          <dt class="cw-supporting-text">{row().label}</dt>
          <dd class="cw-section-label">
            {row().value}{row().value !== '—' && row().unit ? ' ' + row().unit : ''}
          </dd>
        </div>
      }</For>
    </dl>
  );
}

export function Live(props: Props) {
  const metrics = createMemo(() => [...liveMetrics(props.status, props.locale), ...tireMetrics(props.status, props.locale)]);
  return (
    <Show when={metrics().length} fallback={<p role="status">{props.t.empty}</p>}>
      <Values rows={metrics()} />
    </Show>
  );
}

const perModule = 6;
const number = (id: number) => String(id + 1).padStart(2, '0');

export function Cells(props: Props) {
  const [selected, select] = createSignal(0);
  const modules = createMemo(() => Math.max(Math.ceil(props.status.cells.length / perModule), props.status.deterioration.length));
  const index = () => selected() < modules() ? selected() : 0;
  const metric = (key: string, label: string, n: number | null, unit: string, digits = 0): Metric =>
    ({ key, label, value: formatNumber(n, props.locale, digits), unit });
  const summary = createMemo(() => {
    const { cells, values } = props.status;
    const valid = cells.filter((v): v is number => Number.isFinite(v));
    const result: Metric[] = [];
    if (valid.length) {
      const min = Math.min(...valid);
      const max = Math.max(...valid);
      result.push(
        metric('count', props.t.count, valid.length, ''),
        metric('min', props.t.min, min, 'V', 3),
        metric('mean', props.t.mean, valid.reduce((a, b) => a + b, 0) / valid.length, 'V', 3),
        metric('max', props.t.max, max, 'V', 3),
        metric('spread', props.t.spread, (max - min) * 1000, 'mV'),
      );
    }
    if (Number.isFinite(values.soh)) result.push(metric('soh', props.t.health, values.soh, '%', 1));
    return result;
  });
  const moduleRows = createMemo(() => {
    const start = index() * perModule;
    const rows = props.status.cells.slice(start, start + perModule).map((value, i) =>
      metric('cell' + (start + i + 1), props.t.cell + ' ' + (start + i + 1), value, 'V', 3));
    if (index() < props.status.deterioration.length) rows.push(
      metric('deterioration', props.t.deterioration, props.status.deterioration[index()], '%', 1),
    );
    return rows;
  });
  return (
    <Show when={props.status.profile !== 'ice'} fallback={<p role="status">{props.t.noCells}</p>}>
      <Show when={summary().length}><Values rows={summary()} /></Show>
      <Show when={!summary().length && !modules()}><p role="status">{props.t.empty}</p></Show>
      <Show when={modules()}>
        <div class="bt-field" data-obd="module">
          <span class="cw-section-label">{props.t.module}</span>
          <SelectField label={props.t.module} value={String(index())} onChange={value => select(Number(value))}
            options={Array.from({ length: modules() }, (_, i) => ({ value: String(i), label: 'M' + number(i) }))} />
        </div>
        <Values rows={moduleRows()} />
      </Show>
      <Show when={props.status.temperatures.length}>
        <h3 class="cw-section-label">{props.t.temperatures}</h3>
        <Values rows={props.status.temperatures.map((v, i) => metric('temp' + i, 'B' + number(i), v, '°C'))} />
      </Show>
    </Show>
  );
}

export function Diagnostics(props: Props & { ecu: string }) {
  const rows = createMemo(() => props.status.watching !== props.ecu ? [] : props.status.rows.map(row => {
    const value = row.hex ? decodeDid(row.did, row.hex, props.locale, props.ecu) : '—';
    return {
      key: row.did, label: row.did,
      value: row.hex && value !== row.hex ? value + ' · ' + row.hex : value,
      unit: row.age == null ? '' : '· ' + formatNumber(row.age, props.locale, 1) + ' ' + props.t.age,
    };
  }));
  return (
    <Show when={rows().length} fallback={<p role="status">{props.t.empty}</p>}>
      <Values rows={rows()} />
    </Show>
  );
}

export function Link(props: Props) {
  const rows = createMemo(() => {
    const { status, t, locale } = props;
    const states: Record<string, string> = {
      waiting: t.waiting, off: t.off, radio: t.radio, searching: t.scanning,
      connecting: t.connecting, polling: t.polling, error: t.failed,
    };
    const row = (key: string, label: string, value: string) => ({ key, label, value: value || '—', unit: '' });
    return [
      row('dongle', t.dongle, status.dongle), row('address', t.savedAddress, status.address),
      row('onroad', t.onroad, status.onroad ? t.on : t.off),
      row('state', t.state, status.running ? states[status.state] ?? '—' : t.stale),
      row('connected', t.link, status.running && status.connected ? t.connected : t.disconnected),
      row('qps', t.qps, status.running ? formatNumber(status.qps, locale, 2) : '—'),
      row('last_error', t.lastError, status.last_error ? t.linkError : '—'),
    ];
  });
  return <><Values rows={rows()} /><p class="cw-supporting-text">{props.t.hint}</p></>;
}
