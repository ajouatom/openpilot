import { createSignal, For, Show } from 'solid-js';
import type { SettingChange, SettingsSnapshot } from '@carrot/protocol';
import { Badge, Button, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { History } from './history';
import { historyLabels, sourceLabel } from './historyLabels';
import { itemTitle, settingValue } from './queries';
import type { Value } from './ValueField';

const precise = {
  year: 'numeric', month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false,
} as const;

/** The changes of one setting. Only the newest one can be undone, while its result is still in place. */
export function SettingHistory(props: {
  snapshot: SettingsSnapshot; name: string; locale: Locale; history: History; undo?: (value: Value) => void;
}) {
  const t = () => historyLabels[props.locale];
  const [limit, setLimit] = createSignal(10);
  const changes = () => props.history.data()?.changes ?? [];
  const total = () => props.history.data()?.total ?? 0;
  const format = (value: Value) => settingValue(props.snapshot, props.name, props.locale, value);
  const reversible = (entry: SettingChange, index: number) => index === 0 && !!props.undo
    // The device accepts research consent only from its own switch.
    && !(props.name === 'CarrotResearchMode' && entry.prev !== 0)
    && props.history.status() !== 'loading' && entry.next === props.snapshot.values[props.name] && entry.prev !== entry.next;
  return (
    <div class="setting-context-block">
      <div class="setting-context-block__head">
        <span class="setting-context-block__name">{t().title}</span>
        <Show when={total() > 0}>
          <span class="setting-context-block__sub">{t().recent.replace('{count}', String(total()))}</span>
        </Show>
      </div>
      <Show when={props.history.data()} fallback={
        <Show when={props.history.status() === 'failed'} fallback={<p role="status"><Spinner size="sm" /> {t().loading}</p>}>
          <div class="app-prefs-group__actions">
            <p role="alert">{t().unavailable}</p>
            <Button size="sm" onClick={props.history.reload}>{t().retry}</Button>
          </div>
        </Show>
      }>
        <Show when={changes().length > 0} fallback={<p class="setting-context-empty">{t().empty}</p>}>
          <ol class="setting-history-rows">
            <For each={changes().slice(0, limit())}>{(entry, index) =>
              <li class="setting-history-row">
                <div class="setting-history-row__main">
                  <div class="setting-history-row__values">
                    <span class="setting-history-row__prev">{format(entry.prev)}</span>
                    <span class="setting-history-row__arrow" aria-hidden="true">→</span>
                    <span class="setting-history-row__next">{format(entry.next)}</span>
                  </div>
                  <div class="setting-history-row__meta">
                    <time class="setting-history-row__time" datetime={new Date(entry.ts * 1000).toISOString()}>
                      {new Date(entry.ts * 1000).toLocaleString(props.locale, precise)}
                    </time>
                    <Badge>{sourceLabel(entry.source, props.locale)}</Badge>
                  </div>
                </div>
                <Show when={reversible(entry, index())}>
                  <Button variant="ghost" size="sm" onClick={() => props.undo?.(entry.prev)}>
                    {t().undo}
                  </Button>
                </Show>
              </li>
            }</For>
          </ol>
          <Show when={changes().length > limit()}>
            <Button variant="ghost" size="sm" onClick={() => setLimit(limit() + 20)}>{t().more}</Button>
          </Show>
        </Show>
      </Show>
    </div>
  );
}
