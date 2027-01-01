import { createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import { Button, Checkbox, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { localFields, localToday, previewRange, rangeKinds, rangeQuery, rangeUrl, spanLabel, utcOffset, type RangeKind, type RangePlan, type TimeSpan } from './by-time';
import { downloadLabels } from './labels';
import '../../diagnostics/depth.css';
import './download.css';

const every = Object.keys(rangeKinds) as RangeKind[];

/** A TAR of everything recorded between two Korean times, over any number of drives. */
export function ByTimeDialog(props: { locale: Locale; span?: TimeSpan; close: () => void }) {
  const t = () => downloadLabels[props.locale];
  const logs = () => labels[props.locale];
  const { span } = props;
  const known = !!span && span.start > 0 && span.end > span.start;
  const { start, end } = known ? span : localToday();
  const [from, setFrom] = createSignal(localFields(start));
  const [until, setUntil] = createSignal(localFields(end));
  const [kinds, setKinds] = createSignal<readonly RangeKind[]>(every);
  const [result, setResult] = createSignal<{ plan: RangePlan; query: string } | 'checking' | 'invalidTime' | 'choose' | 'error'>();
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  /** A checked list belongs to the times and files it was made for. */
  function reset() {
    request?.abort();
    setResult(undefined);
  }

  async function check() {
    reset();
    const query = rangeQuery(from().date + 'T' + from().time, until().date + 'T' + until().time, kinds());
    if (!query) return setResult('invalidTime');
    if (!kinds().length) return setResult('choose');
    const { signal } = request = new AbortController();
    setResult('checking');
    try {
      const plan = await previewRange(query, signal);
      if (!signal.aborted) setResult({ plan, query });
    } catch {
      if (!signal.aborted) setResult('error');
    }
  }
  onSettled(() => { if (known) void check(); });

  const ready = () => {
    const state = result();
    return typeof state === 'object' ? state : undefined;
  };
  const href = () => {
    const state = ready();
    return state?.plan.fileCount ? rangeUrl(state.query) : undefined;
  };
  const summary = ({ segments, fileCount, bytes }: RangePlan) => fileCount
    ? [logs().segments(segments.filter(item => Object.keys(item.files).length).length), t().files(fileCount), fileSize(bytes, props.locale)].join(' · ')
    : t().none;
  const missing = ({ missing }: RangePlan) =>
    every.flatMap(kind => missing[rangeKinds[kind]] ? [t()[kind] + ': ' + t().missing(missing[rangeKinds[kind]]!)] : []);

  const Moment = (field: { name: string; value: () => ReturnType<typeof localFields>; set: typeof setFrom }) => (
    <fieldset class="log-download__scope">
      <legend>{field.name}</legend>
      <div class="log-download__moment">
        <input class="diag-field" type="date" required aria-label={t().dateOf(field.name)} value={field.value().date}
          onInput={event => { reset(); field.set({ ...field.value(), date: event.currentTarget.value }); }} />
        <input class="diag-field" type="time" step="1" required aria-label={t().timeOf(field.name)} value={field.value().time}
          onInput={event => { reset(); field.set({ ...field.value(), time: event.currentTarget.value }); }} />
      </div>
    </fieldset>
  );
  const Ranges = (list: { title: string; lines: string[] }) => (
    <Show when={list.lines.length}>
      <div class="log-download__ranges">
        <strong class="cw-section-label">{list.title}</strong>
        <ul><For each={list.lines}>{line => <li>{line}</li>}</For></ul>
      </div>
    </Show>
  );

  return (
    <Dialog open class="log-download" title={t().byTime} closeLabel={logs().close} onClose={props.close}
      footer={<>
        <Button onClick={props.close}>{logs().close}</Button>
        <Show when={href()} fallback={<Button variant="primary" disabled>{t().tar}</Button>}>
          {link => <a class="cw-btn cw-btn--primary" download="" href={link()}>{t().tar}</a>}
        </Show>
      </>}>
      <p class="cw-supporting-text">{t().timezone(utcOffset())}</p>
      <p class="cw-supporting-text">{t().whole}</p>
      <Moment name={t().start} value={from} set={setFrom} />
      <Moment name={t().end} value={until} set={setUntil} />
      <fieldset class="log-download__scope">
        <legend>{t().types}</legend>
        <For each={every}>{kind =>
          <Checkbox label={t()[kind]} checked={kinds().includes(kind)} onChange={checked => {
            reset();
            setKinds(previous => every.filter(key => key === kind ? checked : previous.includes(key)));
          }} />
        }</For>
      </fieldset>
      <Button onClick={() => void check()}>{t().check}</Button>
      <div class="log-download__result" role="status">
        <Show when={result() === 'checking'}><span><Spinner size="sm" /> {t().checking}</span></Show>
        <Show when={result() === 'invalidTime'}>{t().invalidTime}</Show>
        <Show when={result() === 'choose'}>{t().choose}</Show>
        <Show when={result() === 'error'}>{t().rangeError}</Show>
        <Show when={ready()}>{state => <>
          <strong>{summary(state().plan)}</strong>
          <Ranges title={t().included} lines={state().plan.included.map(spanLabel)} />
          <Ranges title={t().gaps} lines={state().plan.gaps.map(spanLabel)} />
          <Ranges title={t().absent} lines={missing(state().plan)} />
          <Show when={state().plan.untimedCount}><p class="cw-supporting-text">{t().untimed(state().plan.untimedCount)}</p></Show>
        </>}</Show>
      </div>
    </Dialog>
  );
}
