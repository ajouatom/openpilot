import { createMemo, createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { SettingRowFrame } from '@/shared/ui/setting-row';
import { LinkList } from '../LinkList';
import { copy } from './labels';
import type { settingsPage } from './queries';
import { editableSetting, SettingEditor, type SaveSetting, type SaveUnit } from './SettingEditor';
import type { SettingsTools } from './tools';
import { isSettingSwitch } from './ValueField';

type Sections = ReturnType<typeof settingsPage>['sections'];

export function SettingRows(props: {
  sections: Sections; nested: boolean; snapshot: SettingsSnapshot; locale: Locale;
  save: SaveSetting; saveUnit: SaveUnit; tools: SettingsTools;
}) {
  const t = () => copy[props.locale];
  const [requested, setRequested] = createSignal<string>();
  const starred = (name: string) => props.snapshot.favorites?.includes(name) ?? false;
  const toggle = async (name: string) => {
    if (props.tools.busy()) return;
    const button = document.activeElement?.closest<HTMLElement>('.setting-row__favorite');
    const row = button?.closest('.setting-row');
    const fallback = row?.nextElementSibling ?? row?.previousElementSibling;
    const pane = row?.closest<HTMLElement>('.cw-drill-pane');
    setRequested(name);
    await props.tools.setFavorite(name, !starred(name));
    requestAnimationFrame(() => {
      if (!button || !pane?.isConnected || document.activeElement !== document.body) return;
      const next = button.isConnected ? button : fallback?.querySelector<HTMLElement>('.setting-row__favorite')
        ?? pane.querySelector<HTMLElement>('.cw-page-back') ?? pane;
      next.focus({ preventScroll: true });
    });
  };

  // The server replaces the entire snapshot on save. Key controls by setting, not by response object.
  return (
    <For each={props.sections.map((_, i) => i)}>{i => {
      const section = () => props.sections[i];
      const rows = createMemo(() => {
        const entries = new Map<string, Sections[number]['rows'][number]>();
        for (const row of section().rows) if (row.name) entries.set(row.name, row);
        return entries;
      });
      return (
        <section class="app-prefs-group">
          <Show when={section().title}>
            <Show when={props.nested} fallback={<h2 class="cw-section-label">{section().title}</h2>}>
              <h3 class="cw-section-label">{section().title}</h3>
            </Show>
          </Show>
          <Show when={rows().size > 0} fallback={<LinkList entries={section().rows} compact />}>
            <div class="settings-list">
              <For each={Array.from(rows().keys())}>{name => {
                const row = () => rows().get(name)!;
                const item = () => props.snapshot.items[name];
                const description = () => item().description[props.locale === 'zh-Hans' ? 'zh' : props.locale];
                const lines = createMemo(() => description().split('\n').map(s => s.trim()).filter(Boolean));
                const editor = createMemo(() => editableSetting(props.snapshot, name));
                return (
                  <SettingRowFrame name={name} title={row().title} href={row().href} lines={lines()}
                    kind={editor() && isSettingSwitch(item()) ? 'switch' : item().control ?? 'value'}
                    links={row().children} linkLabel={t().children}
                    favorite={props.snapshot.favorites && props.snapshot.can_customize ? {
                      selected: starred(name), disabled: props.tools.busy(), toggle: () => void toggle(name),
                      label: starred(name) ? t().removeFavorite : t().addFavorite,
                    } : undefined}>
                    <Show keyed when={editor()?.name} fallback={<span class="cw-supporting-text">{row().detail}</span>}>
                      {key => <SettingEditor inline name={key} title={row().title} description={description()}
                        snapshot={props.snapshot} version={editor()!.version} locale={props.locale}
                        save={props.save} saveUnit={props.saveUnit} busy={props.tools.busy()} />}
                    </Show>
                    <Show when={requested() === name && props.tools.error()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
                  </SettingRowFrame>
                );
              }}</For>
            </div>
          </Show>
        </section>
      );
    }}</For>
  );
}
