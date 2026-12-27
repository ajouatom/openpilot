import { createMemo, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { SettingRowFrame } from '@/shared/ui/setting-row';
import type { Edits } from './edits';
import { copy } from './labels';
import { descriptionLines, itemTitle, needsRestart, type settingsPage } from './queries';
import type { SettingsTools } from './tools';
import { isSettingSwitch, validValue, ValueField, type Value } from './ValueField';

type Sections = ReturnType<typeof settingsPage>['sections'];

/** Rebuild a control only when the car or branch gives the setting another range. */
export const controlKey = (snapshot: SettingsSnapshot, name: string) => {
  const { min, max, unit, control } = snapshot.items[name];
  return [name, min, max, unit, control].join();
};

/** One setting with its everyday control, in a device list or inside a profile. */
export function SettingRow(props: {
  name: string; snapshot: SettingsSnapshot; locale: Locale; tools: SettingsTools; open: (name: string) => void;
  links?: { name: string; title: string }[]; hint?: string;
  value: Value | undefined; editable: boolean; change: (value: Value) => void;
  multiply?: (index: number) => void; problem?: string;
}) {
  const t = () => copy[props.locale];
  const item = () => props.snapshot.items[props.name];
  const title = () => itemTitle(item(), props.name, props.locale);
  const lines = createMemo(() => descriptionLines(item(), props.locale));
  const starred = () => props.snapshot.favorites?.includes(props.name) ?? false;
  const problem = () => props.tools.favoriteError() === props.name ? t().failed : props.problem;
  function star() {
    const row = document.activeElement?.closest('.setting-row');
    const fallback = row?.nextElementSibling ?? row?.previousElementSibling;
    const pane = row?.closest<HTMLElement>('.cw-drill-pane');
    props.tools.toggleFavorite(props.name);
    // The favorites list drops the row. Keep the keyboard in the list.
    requestAnimationFrame(() => {
      if (!pane?.isConnected || document.activeElement !== document.body) return;
      const next = fallback?.isConnected ? fallback.querySelector<HTMLElement>('.setting-row__favorite') : undefined;
      (next ?? pane.querySelector<HTMLElement>('.cw-page-back') ?? pane).focus({ preventScroll: true });
    });
  }
  return (
    <SettingRowFrame name={props.name} title={title()} lines={lines()} onOpen={props.open} problem={problem()}
      kind={isSettingSwitch(item()) ? 'switch' : item().control ?? 'value'} defaultHint={props.hint}
      restart={needsRestart(item()) ? t().restart : undefined} links={props.links} linkLabel={t().children}
      favorite={props.snapshot.favorites && props.snapshot.can_customize ? {
        selected: starred(), toggle: star, label: starred() ? t().removeFavorite : t().addFavorite,
      } : undefined}>
      <Show keyed when={props.value !== undefined && validValue(item(), props.name, props.value) && controlKey(props.snapshot, props.name)}
        fallback={<span class="cw-supporting-text">{t().unavailable}</span>}>
        <ValueField name={props.name} label={title()} snapshot={props.snapshot} locale={props.locale} value={props.value!}
          disabled={!props.editable} change={props.change} onMultiplierChange={props.multiply} />
      </Show>
    </SettingRowFrame>
  );
}

/** Below the page title on a phone, below the group title beside the list. */
export function SectionHeading(props: { title: string; count?: number; compact: boolean }) {
  return (
    <h3 aria-level={props.compact ? 2 : 3} class="cw-section-label device-settings__section-title">
      <span>{props.title}</span>
      <Show when={props.count}><span class="device-settings__count">{props.count}</span></Show>
    </h3>
  );
}

export function SettingRows(props: {
  sections: Sections; snapshot: SettingsSnapshot; locale: Locale; compact: boolean; edits: Edits; tools: SettingsTools; open: (name: string) => void;
}) {
  // Every read replaces the snapshot. Key rows by setting, not by response object.
  return (
    <div class="device-settings__sections">
      <For each={props.sections} keyed={false}>{section => {
        const rows = createMemo(() => new Map(section().rows.flatMap(row => row.name ? [[row.name, row] as const] : [])));
        return (
          <section class="device-settings__section">
            <Show when={section().title}><SectionHeading title={section().title} count={section().count} compact={props.compact} /></Show>
            <div class="settings-list">
              <For each={Array.from(rows().keys())}>{name =>
                <SettingRow name={name} snapshot={props.snapshot} locale={props.locale} tools={props.tools} open={props.open}
                  links={rows().get(name)?.children} hint={rows().get(name)?.hint} value={props.snapshot.values[name]}
                  editable={props.edits.editable(name)} change={value => props.edits.change({ name, value })}
                  multiply={props.snapshot.unit_indices ? index => void props.edits.multiply(name, index) : undefined}
                  problem={props.edits.problem(name)} />
              }</For>
            </div>
          </section>
        );
      }}</For>
    </div>
  );
}
