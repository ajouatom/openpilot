import { For } from 'solid-js';
import { DetailHeader } from '@/shared/ui/detail-header';
import { IconChevronRight } from '@carrot/ui';
import {
  catalogSignal,
  localizedText,
  type SettingGroup,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import { type SettingsIndexProps, type SettingsCollection } from './SettingsCategoryNav';

export interface SettingsMobileBarProps {
  activeGroup: SettingGroup | null;
  collection: SettingsCollection | null;
  onBack: () => void;
}

/**
 * Step 1 (primary pane) of the mobile 2-step drilldown.
 * Stays mounted inside `.cw-drill-pane--primary` so its scroll position is
 * preserved natively without `window.scrollTo` or unmount flicker.
 */
export function SettingsMobileIndex(props: SettingsIndexProps) {
  const categories = () => catalogSignal()?.categories ?? [];

  return (
    <nav class="settings-drill-index" aria-label={t('settingsCategoriesLabel')}>
      <div class="settings-drill-cat">
        <div class="settings-drill-card">
          <For each={props.collections}>
            {(collection) => (
              <button
                type="button"
                class="settings-drill-row"
                data-group={collection.id}
                onClick={() => props.onSelectCollection(collection.id)}
              >
                <span class="settings-drill-row__label settings-drill-row__label--icon">
                  <collection.icon class="settings-cat-link__star" />
                  <span>{collection.title()}</span>
                </span>
                <span class="settings-drill-row__meta">
                  <span class="settings-drill-row__count">{collection.count()}</span>
                  <IconChevronRight class="settings-drill-row__chevron" />
                </span>
              </button>
            )}
          </For>
        </div>
      </div>

      <For each={categories()}>
        {(cat) => (
          <section class="settings-drill-cat" aria-labelledby={`drill-cat-${cat.id}`}>
            <h2 id={`drill-cat-${cat.id}`} class="cw-section-label settings-drill-cat__title">
              {localizedText(cat.labels, locale(), cat.id)}
            </h2>
            <div class="settings-drill-card">
              <For each={cat.groups}>
                {(group) => (
                  <button
                    type="button"
                    class="settings-drill-row"
                    data-group={group.id}
                    onClick={() => props.onSelectGroup(cat.id, group.id)}
                  >
                    <span class="settings-drill-row__label">
                      {localizedText(group.labels, locale(), group.id)}
                    </span>
                    <span class="settings-drill-row__meta">
                      <span class="settings-drill-row__count">{group.count}</span>
                      <IconChevronRight class="settings-drill-row__chevron" />
                    </span>
                  </button>
                )}
              </For>
            </div>
          </section>
        )}
      </For>
    </nav>
  );
}

/** Sticky group title and count for the compact detail pane. */
export function SettingsMobileBar(props: SettingsMobileBarProps) {
  const activeTitle = () => props.collection?.title() ?? (props.activeGroup
    ? localizedText(props.activeGroup.labels, locale(), props.activeGroup.id)
    : '');
  const activeCount = () => props.collection?.count() ?? props.activeGroup?.count ?? 0;

  return (
    <DetailHeader class="settings-drill-bar" title={activeTitle()} back={props.onBack}
      backClass="settings-drill-bar__back" backLabel={t('settingsReturnToList')}>
      <span class="cw-supporting-text detail-header__meta settings-drill-bar__count">
        {t('settingsCategoryCount', { count: activeCount() })}
      </span>
    </DetailHeader>
  );
}
