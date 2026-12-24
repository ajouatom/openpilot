import { createEffect, createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities, type EditSource, type SettingsSnapshot } from '@carrot/protocol';
import { Badge, Button, Dialog, IconReset, TabPanel, TabPanels, Tabs, type TabItem } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { SettingFacts } from '@/shared/ui/setting-detail';
import { visionPath } from '../menus';
import type { Edits } from './edits';
import { createHistory } from './history';
import { copy } from './labels';
import { PopularPanel } from './PopularPanel';
import { popularCopy } from './popularLabels';
import type { ProfileEdits } from './ProfileView';
import {
  descriptionLines, itemTitle, needsRestart, relatedSettings, settingValue, usesModelSettings, type settingsPage,
} from './queries';
import { SettingHistory } from './SettingHistory';
import { controlKey } from './SettingRows';
import type { SettingsTools } from './tools';
import { validValue, ValueField, type Value } from './ValueField';
import './setting-dialog.css';

type Section = 'description' | 'popular' | 'history';
type Detail = NonNullable<ReturnType<typeof settingsPage>['detail']>;

/** One setting over its list. The row keeps the everyday control. */
export function SettingDialog(props: {
  detail: Detail | undefined; snapshot: SettingsSnapshot; locale: Locale;
  features?: Capabilities; tools: SettingsTools; profile?: ProfileEdits; edits: Edits;
  open: (name: string) => void; onSaved: (message: string) => void; onClose: () => void;
}) {
  const t = () => copy[props.locale];
  const tabs = () => popularCopy[props.locale];
  const prefix = createUniqueId();
  let content: HTMLDivElement | undefined;
  // Keep the last setting on screen while the window closes.
  const shown = createMemo<Detail | undefined>(previous => props.detail ?? previous);
  // Every reading brings a new detail object. The window must not close and open again for it.
  const opened = createMemo(() => !!props.detail);
  const name = () => shown()?.name ?? '';
  const item = () => props.snapshot.items[name()];
  const title = () => item() ? itemTitle(item(), name(), props.locale) : '';
  const value = (): Value | undefined => props.profile ? props.profile.value(name()) : props.snapshot.values[name()];
  const writable = () => props.profile ? props.profile.editable(name()) : props.edits.editable(name());
  const problem = () => props.profile ? undefined : props.edits.problem(name());
  const isDefault = () => value() === item()?.default;
  function apply(next: Value, source: EditSource | undefined, message: string) {
    if (!props.detail) return;
    const text = message.replace('{title}', title).replace('{value}', () => settingValue(props.snapshot, name(), props.locale, next));
    if (props.profile) {
      void props.profile.set(name(), next).then(saved => saved && props.onSaved(text));
    } else if (value() === next) props.onSaved(text);
    else props.edits.change({ name: name(), value: next, source, done: () => props.onSaved(text) });
  }
  const readOnlyHint = () => props.profile ? t().profileReadOnly
    : props.snapshot.versions && value() !== undefined ? t().deviceOnly : t().readOnly;

  const history = createHistory(() => {
    if (!props.detail || props.profile || !props.tools.hasHistory() || !Object.hasOwn(props.snapshot.items, props.detail.name)) return;
    const { name } = props.detail;
    // The version changes once the device has the value, not while it is only shown here.
    return { name, key: props.snapshot.versions?.[name] ?? JSON.stringify(props.snapshot.values[name] ?? null) };
  });
  const [tab, setTab] = createSignal<{ name: string; tab: Section }>();
  const sections = createMemo(() => {
    const items: TabItem<Section>[] = [{ value: 'description', label: tabs().description }];
    if (supportsFeature(props.features, 'setting_popular_values')) items.push({ value: 'popular', label: tabs().popular });
    if (!props.profile && props.tools.hasHistory())
      // The count arrives later. Reading it here would replace the tabs and drop the focus.
      items.push({ value: 'history', label: tabs().history, get count() { return history.data()?.total; } });
    return items;
  });
  const section = (): Section => {
    const selected = tab();
    return selected?.name === name() && sections().some(entry => entry.value === selected.tab) ? selected.tab : 'description';
  };
  createEffect(() => props.detail && (props.profile?.id ?? '') + ':' + props.detail.name, (key, previous) => {
    // A saved value replaces the snapshot. The same setting stays where it was.
    if (key === previous) return;
    setTab(undefined);
    if (!key || !previous) return;
    // The window stays open between linked settings. Start each one at the top.
    const frame = requestAnimationFrame(() => {
      content?.focus({ preventScroll: true });
      const body = content?.closest('.cw-dialog__body');
      if (body) body.scrollTop = 0;
    });
    return () => cancelAnimationFrame(frame);
  });
  const related = createMemo(() => item() ? relatedSettings(props.snapshot, name(), props.locale) : []);

  return (
    <Dialog open={opened()} backBehavior="route" title={title()} closeLabel={t().close} onClose={props.onClose}
      footer={
        <>
          <Button variant="ghost" size="sm" disabled={!writable() || isDefault() || !validValue(item(), name(), item().default)}
            onClick={() => {
              apply(item().default, 'reset_defaults', t().resetDone);
              // The button switches off with the default value. Keep the keyboard in the window.
              content?.focus({ preventScroll: true });
            }}>
            <IconReset class="cw-icon cw-icon--sm" /> {t().reset}
          </Button>
          <span class="setting-dialog__spacer" />
          <Button variant="secondary" size="sm" onClick={props.onClose}>{t().close}</Button>
        </>
      }>
      <Show when={shown() && item()}>
        <div class="setting-dialog" ref={content} tabindex="-1" role="group" aria-label={title()}>
          <div class="setting-dialog__meta">
            <Show when={props.profile}>{profile => <strong>{profile().name}</strong>}</Show>
            <code class="setting-dialog__pid">{name()}</code>
            <Show when={item().risk === 'high' || item().risk === 'medium'}>
              <Badge tone={item().risk === 'high' ? 'danger' : 'warning'}>
                {item().risk === 'high' ? t().riskHigh : t().riskMedium}
              </Badge>
            </Show>
          </div>
          <SettingFacts currentLabel={t().current} defaultLabel={t().default} rangeLabel={t().range}
            current={settingValue(props.snapshot, name(), props.locale, value())}
            defaultValue={shown()!.default} range={shown()!.range} />
          <Show when={problem()}><p role="alert">{problem()}</p></Show>
          <Show when={!writable()}><p class="cw-supporting-text">{readOnlyHint()}</p></Show>
          <Show when={needsRestart(item())}><p class="cw-supporting-text">{t().restartHint}</p></Show>
          {/* These have no row of their own. */}
          <Show keyed when={(item().detail_parent || item().search_only) && value() !== undefined
            && validValue(item(), name(), value()!) && controlKey(props.snapshot, name())}>
            <ValueField name={name()} label={title()} snapshot={props.snapshot} locale={props.locale} value={value()!}
              disabled={!writable()} change={next => apply(next, undefined, t().detailDone)}
              onMultiplierChange={!props.profile && props.snapshot.unit_indices
                ? index => void props.edits.multiply(name(), index) : undefined} />
          </Show>
          <Tabs items={sections()} value={section()} onChange={next => setTab({ name: name(), tab: next })}
            ariaLabel={tabs().tabs} idPrefix={prefix} size="sm" />
          <TabPanels activeKey={section()} resetKey={name()}>
            <TabPanel idPrefix={prefix} value="description" active={section() === 'description'}>
              <div class="setting-dialog__desc">
                <For each={descriptionLines(item(), props.locale)}>{line => <p>{line}</p>}</For>
              </div>
              <Show when={related().length > 0}>
                <section class="setting-dialog__links">
                  <h3 class="cw-section-label">{t().related}</h3>
                  <For each={related()}>{entry =>
                    <button type="button" class="setting-dialog__link" onClick={() => props.open(entry.name)}>{entry.title}</button>
                  }</For>
                </section>
              </Show>
              <Show when={usesModelSettings(name())}>
                <a class="setting-dialog__link" href={visionPath}>{t().onnx}</a>
              </Show>
            </TabPanel>
            <Show when={sections().some(entry => entry.value === 'popular')}>
              <TabPanel idPrefix={prefix} value="popular" active={section() === 'popular'}>
                <Show when={section() === 'popular' && !!props.detail}>
                  <PopularPanel name={name()} locale={props.locale} snapshot={props.snapshot} current={value()}
                    select={writable() ? next => apply(next, 'popular', t().popularDone) : undefined}
                    canRefresh={supportsFeature(props.features, 'refresh_setting_popular_values')} />
                </Show>
              </TabPanel>
            </Show>
            <Show when={sections().some(entry => entry.value === 'history')}>
              <TabPanel idPrefix={prefix} value="history" active={section() === 'history'}>
                <Show keyed when={name()}>{key =>
                  <SettingHistory name={key} snapshot={props.snapshot} locale={props.locale} history={history}
                    undo={writable() ? previous => apply(previous, 'undo', t().undoDone) : undefined} />
                }</Show>
              </TabPanel>
            </Show>
          </TabPanels>
        </div>
      </Show>
    </Dialog>
  );
}
