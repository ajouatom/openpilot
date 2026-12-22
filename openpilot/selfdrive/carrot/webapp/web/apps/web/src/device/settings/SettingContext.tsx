import { createEffect, createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import { TabPanel, TabPanels, Tabs, type TabItem } from '@carrot/ui';
import { supportsFeature, type Capabilities, type SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { popularCopy } from './popularLabels';
import { PopularPanel } from './PopularPanel';
import { settingValue } from './queries';
import type { SettingsTools } from './tools';

type Section = 'description' | 'popular' | 'history';

export function SettingContext(props: {
  snapshot: SettingsSnapshot; name: string; description: string; locale: Locale;
  features?: Capabilities; tools: SettingsTools; select?: (value: number | string) => void;
}) {
  const prefix = createUniqueId();
  const t = () => popularCopy[props.locale];
  const labels = () => copy[props.locale];
  const [active, setActive] = createSignal<{ name: string; tab: Section }>();
  const popular = () => supportsFeature(props.features, 'setting_popular_values');
  const tabs = createMemo(() => {
    const items: TabItem<Section>[] = [{ value: 'description', label: t().description }];
    if (popular()) items.push({ value: 'popular', label: t().popular });
    if (props.tools.enabled()) items.push({ value: 'history', label: t().history });
    return items;
  });
  const section = (): Section => {
    const selected = active();
    return selected?.name === props.name && tabs().some(item => item.value === selected.tab)
      ? selected.tab : 'description';
  };
  const entries = () => props.tools.audit()?.history.filter(entry => entry.name === props.name) ?? [];
  const format = (value: string | number) => settingValue(props.snapshot, props.name, props.locale, value);
  createEffect(() => section() === 'history', open => { if (open) void props.tools.readHistory(); });

  const description = () => (
    <div class="app-prefs-group">
      <For each={props.description.split('\n')}>{line => <p>{line}</p>}</For>
      <p class="cw-supporting-text">{props.name}</p>
    </div>
  );
  return (
    <Show when={tabs().length > 1} fallback={description()}>
      <Tabs items={tabs()} value={section()} onChange={tab => setActive({ name: props.name, tab })} ariaLabel={t().tabs} idPrefix={prefix} size="sm" />
      <TabPanels activeKey={section()} resetKey={props.name}>
        <TabPanel idPrefix={prefix} value="description" active={section() === 'description'}>
          {description()}
        </TabPanel>
        <Show when={popular()}>
          <TabPanel idPrefix={prefix} value="popular" active={section() === 'popular'}>
            <Show when={section() === 'popular'}>
              <PopularPanel name={props.name} locale={props.locale} snapshot={props.snapshot} select={props.select}
                canRefresh={supportsFeature(props.features, 'refresh_setting_popular_values')} />
            </Show>
          </TabPanel>
        </Show>
        <Show when={props.tools.enabled()}>
          <TabPanel idPrefix={prefix} value="history" active={section() === 'history'}>
            <Show when={!props.tools.busy()} fallback={<p role="status">{labels().loading}</p>}>
              <Show when={props.tools.audit()?.history_available && !props.tools.error()} fallback={<p>{labels().noHistory}</p>}>
                <ol class="setting-history-rows">
                  <For each={entries()} fallback={<li class="cw-supporting-text">{labels().emptyHistory}</li>}>{entry =>
                    <li class="setting-history-row">
                      <div class="setting-history-row__main">
                        <span class="setting-history-row__values">
                          <span class="setting-history-row__prev">{format(entry.prev)}</span>
                          <span class="setting-history-row__arrow">→</span>
                          <strong class="setting-history-row__next">{format(entry.next)}</strong>
                        </span>
                        <time class="setting-history-row__time">{new Date(entry.ts * 1000).toLocaleString(props.locale)}</time>
                      </div>
                    </li>
                  }</For>
                </ol>
              </Show>
            </Show>
          </TabPanel>
        </Show>
      </TabPanels>
    </Show>
  );
}
