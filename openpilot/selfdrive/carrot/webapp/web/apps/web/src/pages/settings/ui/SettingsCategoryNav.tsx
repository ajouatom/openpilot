import { For } from 'solid-js';
import { SlidingIndicator } from '@carrot/ui';
import {
  catalogSignal,
  localizedText,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';

export const PROFILE_GROUP_PREFIX = '__profile:';

export interface SettingsCollection {
  id: string;
  title: () => string;
  count: () => number;
  icon: typeof import('@carrot/ui').IconSettings;
}

export interface SettingsIndexProps {
  collections: SettingsCollection[];
  onSelectGroup: (categoryId: string, groupId: string) => void;
  onSelectCollection: (id: string) => void;
}

export interface SettingsCategoryNavProps extends SettingsIndexProps {
  activeCategoryId: string;
  activeGroupId: string;
}

/**
 * Desktop left navigation: shares the exact same Favorites + Category -> Group
 * hierarchy as the mobile 2-step drilldown so desktop and mobile stay 100% consistent.
 */
export function SettingsCategoryNav(props: SettingsCategoryNavProps) {
  const categories = () => catalogSignal()?.categories ?? [];

  return (
    <nav class="settings-cat-nav" aria-label={t('settingsCategoriesLabel')}>
      <SlidingIndicator
        track={`${props.activeCategoryId}|${props.activeGroupId}|${locale()}`}
        class="cw-indicator--sidebar"
      />
      <div class="settings-cat-section">
        <For each={props.collections}>
          {(collection) => (
            <button
              type="button"
              class="settings-cat-link"
              data-group={collection.id}
              aria-current={props.activeGroupId === collection.id ? 'page' : undefined}
              onClick={() => props.onSelectCollection(collection.id)}
            >
              <span class="settings-cat-link__label settings-cat-link__label--icon">
                <collection.icon class="settings-cat-link__star" />
                <span>{collection.title()}</span>
              </span>
              <span class="settings-cat-link__count">{collection.count()}</span>
            </button>
          )}
        </For>
      </div>

      <For each={categories()}>
        {(category) => (
          <div class="settings-cat-section">
            <p class="cw-section-label settings-cat-section__title">
              {localizedText(category.labels, locale(), category.id)}
            </p>
            <div class="settings-cat-section__list">
              <For each={category.groups}>
                {(group) => {
                  const active = () =>
                    props.activeCategoryId === category.id && props.activeGroupId === group.id;
                  return (
                    <button
                      type="button"
                      class="settings-cat-link"
                      aria-current={active() ? 'page' : undefined}
                      onClick={() => props.onSelectGroup(category.id, group.id)}
                    >
                      <span class="settings-cat-link__label">
                        {localizedText(group.labels, locale(), group.id)}
                      </span>
                      <span class="settings-cat-link__count">{group.count}</span>
                    </button>
                  );
                }}
              </For>
            </div>
          </div>
        )}
      </For>
    </nav>
  );
}
