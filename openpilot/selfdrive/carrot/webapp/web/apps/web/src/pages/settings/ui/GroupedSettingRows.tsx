import { For, Show, createMemo } from 'solid-js';
import type { JSX } from '@solidjs/web';
import {
  localizedText,
  type SettingCategory,
  type SettingGroup,
  type SettingItem,
  type SettingsCatalog,
} from '@/entities/settings-catalog';
import { locale } from '@/shared/i18n';

function groupItemsByCatalog(
  items: SettingItem[],
  catalog: SettingsCatalog,
): { group: SettingGroup; category: SettingCategory; items: SettingItem[] }[] {
  const allowed = new Set(items.map((item) => item.name));
  const result: { group: SettingGroup; category: SettingCategory; items: SettingItem[] }[] = [];
  for (const category of catalog.categories) {
    for (const group of category.groups) {
      const grouped: SettingItem[] = [];
      for (const section of group.sections) {
        for (const name of section.items) {
          if (!allowed.has(name)) continue;
          const item = catalog.itemByName[name];
          if (item) grouped.push(item);
        }
      }
      if (grouped.length > 0) {
        result.push({ group, category, items: grouped });
      }
    }
  }
  return result;
}

export function GroupedSettingRows(props: {
  catalog: SettingsCatalog;
  items: SettingItem[];
  empty: string;
  row: (item: SettingItem) => JSX.Element;
}) {
  const groups = createMemo(() => groupItemsByCatalog(props.items, props.catalog));
  return (
    <Show when={groups().length > 0} fallback={<p class="settings-empty" role="status">{props.empty}</p>}>
      <div class="settings-group">
        <For each={groups()}>
          {(entry) => (
            <div class="settings-section">
              <h3 class="cw-section-label settings-section__title">
                <span>
                  {localizedText(entry.category.labels, locale(), entry.category.id)} ·{' '}
                  {localizedText(entry.group.labels, locale(), entry.group.id)}
                </span>
                <span class="settings-section__count">{entry.items.length}</span>
              </h3>
              <div class="settings-list">
                <For each={entry.items}>{(item) => props.row(item)}</For>
              </div>
            </div>
          )}
        </For>
      </div>
    </Show>
  );
}
