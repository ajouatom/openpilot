import { createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { readLegacy } from '../legacy';
import { storageLabels, storageParts, storageSize, type StorageReading, type StorageUnit } from './storage-parts';
import './storage.css';

const refreshMs = 10_000;

/** What fills the device's storage. Without a reading there is nothing to show. */
export function Storage(props: { locale: Locale }) {
  const t = () => storageLabels[props.locale];
  const [reading, setReading] = createSignal<StorageReading>();
  const [unit, setUnit] = createSignal<StorageUnit>('GiB');
  const other = () => unit() === 'GiB' ? 'GB' : 'GiB';
  const request = new AbortController();
  const { signal } = request;
  let timer: number | undefined;
  let busy = false;
  async function read() {
    window.clearTimeout(timer);
    if (busy || document.hidden || signal.aborted) return;
    busy = true;
    const next = await readLegacy<StorageReading>('/api/tools/storage', signal).catch(() => undefined);
    busy = false;
    if (signal.aborted) return;
    setReading(next);
    timer = window.setTimeout(read, refreshMs);
  }
  onSettled(() => {
    void read();
    document.addEventListener('visibilitychange', read);
  });
  onCleanup(() => {
    request.abort();
    window.clearTimeout(timer);
    document.removeEventListener('visibilitychange', read);
  });
  const view = () => {
    const data = reading();
    const parts = data && storageParts(data);
    return parts && { ...data, parts };
  };
  return (
    <Show when={view()}>{data => {
      const share = () => data().free * 100 / data().total;
      return (
        <section class="system-storage" aria-label={t().title}>
          <div class="system-storage__line">
            <strong>{storageSize(data().free, unit())} {t().free}</strong>
            <span class="cw-supporting-text">{t().total} {storageSize(data().total, unit())}</span>
            <Button size="sm" variant="ghost" aria-label={t().switch + ' ' + other()} onClick={() => setUnit(other())}>
              {'⇄ ' + other()}
            </Button>
          </div>
          <div class="system-storage__track" aria-hidden="true">
            <For each={data().parts} keyed={false}>{part =>
              <Show when={part().bytes}>
                <div data-kind={part().kind} style={{ width: part().bytes * 100 / data().total + '%' }} />
              </Show>
            }</For>
            <span class="system-storage__free">{share() >= 18 ? Math.round(share()) + '%' : ''}</span>
          </div>
          <dl class="system-storage__legend">
            <For each={data().parts} keyed={false}>{part =>
              <div data-kind={part().kind}><dt>{t()[part().kind]}</dt><dd>{storageSize(part().bytes, unit())}</dd></div>
            }</For>
          </dl>
        </section>
      );
    }}</Show>
  );
}
