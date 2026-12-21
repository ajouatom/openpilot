import { createEffect, createMemo, createSignal, Show } from 'solid-js';
import { Button, IconReset, Spinner } from '@carrot/ui';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { PopularRows } from '@/shared/ui/setting-detail';
import { copy } from './labels';
import { popularCopy } from './popularLabels';
import { popularValues } from './popular';
import { settingValue } from './queries';

type Result = Exclude<Awaited<ReturnType<typeof popularValues>>, string>;

export function PopularPanel(props: {
  name: string; locale: Locale; snapshot: SettingsSnapshot; canRefresh: boolean;
  select?: (value: number) => void;
}) {
  const t = () => popularCopy[props.locale];
  const common = () => copy[props.locale];
  const [result, setResult] = createSignal<Result>();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<'unavailable' | 'parked'>();
  const name = createMemo(() => props.name);
  const number = (count: number) => count.toLocaleString(props.locale);
  const format = (value: number | string) => settingValue(props.snapshot, props.name, props.locale, value);
  let pending: AbortController | undefined;

  async function load(manual: boolean) {
    if (pending) return;
    const controller = pending = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 10000);
    setBusy(true);
    setError(undefined);
    try {
      const data = await popularValues(props.name, manual, controller.signal);
      if (pending !== controller) return;
      if (data === 'parked') setError(data);
      else setResult(data);
    } catch {
      if (pending === controller) {
        setResult(undefined);
        setError('unavailable');
      }
    } finally {
      clearTimeout(timeout);
      if (pending === controller) {
        pending = undefined;
        setBusy(false);
      }
    }
  }

  createEffect(name, () => {
    setResult(undefined);
    void load(false);
    return () => { pending?.abort(); pending = undefined; };
  });

  const message = () => {
    const failure = error();
    if (failure) return t()[failure];
    const data = result();
    if (!data) return '';
    if (data.status === 'no_vehicle') return t().noVehicle;
    if (data.status === 'unavailable') return t().unavailable;
    if (data.status === 'stale') return t().stale;
    return data.entry ? '' : t().empty;
  };
  const send = () => !!result() && result()?.upload !== 'disabled';
  const sampleLabel = () => {
    const count = result()?.entry?.sample;
    return count ? t().sample.replace('{count}', number(count)) : t().popular;
  };
  const choose = (value: number | string) => {
    if (typeof value === 'number') props.select?.(value);
  };

  return (
    <section class="setting-context-block" aria-label={t().popular} aria-busy={busy() ? 'true' : 'false'}>
      <div class="setting-context-block__head">
        <span class="setting-context-block__name">{sampleLabel()}</span>
        <Show when={props.canRefresh && result()?.status !== 'no_vehicle'}>
          <Button size="sm" variant="ghost" disabled={busy()} onClick={() => void load(!!result())}>
            <Show when={busy()} fallback={<IconReset />}><Spinner size="sm" /></Show>
            {send() ? t().share : t().refresh}
          </Button>
        </Show>
      </div>
      <div class={busy() || message() || result()?.upload === 'failed' || result()?.upload === 'uploaded'
        ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">
        <Show when={!busy()} fallback={common().loading}>
          {message()}
          <Show when={!error() && result()?.upload === 'failed'}> {t().rejected}</Show>
          <Show when={!error() && result()?.upload === 'uploaded'}> {t().shared}</Show>
        </Show>
      </div>
      <Show when={result()?.entry}>{entry =>
        <PopularRows rows={entry().top_values} sample={entry().sample} current={props.snapshot.values[props.name]}
          currentLabel={common().current} locale={props.locale} formatValue={format}
          formatCount={count => t().count.replace('{count}', number(count))}
          onSelect={props.select && !busy() ? choose : undefined} />
      }</Show>
      <Show when={result()?.fetchedAt}>{time =>
        <span class="setting-context-block__foot">{t().fetched.replace('{time}', new Date(time() * 1000).toLocaleString(props.locale))}</span>
      }</Show>
    </section>
  );
}
