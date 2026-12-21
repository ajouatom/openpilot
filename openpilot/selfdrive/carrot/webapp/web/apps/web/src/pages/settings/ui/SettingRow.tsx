import { For, Show, createMemo, createUniqueId } from 'solid-js';
import { IconStar, IconStarFilled } from '@carrot/ui';
import { SettingControl } from '@/features/edit-setting';
import {
  catalogSignal,
  settingEditRestriction,
  requiresRestart,
  controlKind,
  defaultDisplay,
  detailItemsFor,
  isFavorite,
  itemDescriptionLines,
  itemTitle,
  setSettingValue,
  settingDefault,
  settingValue,
  toggleFavorite,
  type SettingItem,
  type SettingValue,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';

export interface SettingRowProps {
  item: SettingItem;
  onOpen: (name: string) => void;
  showDefault?: boolean;
  valueOverride?: SettingValue;
  onValueChange?: (next: SettingValue) => void;
}

export function SettingRow(props: SettingRowProps) {
  const id = createUniqueId();
  const title = createMemo(() => itemTitle(props.item, locale()));
  const lines = createMemo(() => itemDescriptionLines(props.item, locale()));
  const value = createMemo(() =>
    props.valueOverride !== undefined
      ? props.valueOverride
      : (settingValue(props.item.name) ?? settingDefault(props.item)),
  );
  const favorite = createMemo(() => isFavorite(props.item.name));
  const kind = createMemo(() => controlKind(props.item));

  const detailChildren = createMemo(() => {
    const cat = catalogSignal();
    if (!cat) return [];
    return detailItemsFor(props.item.name, cat);
  });

  return (
    <div class="setting-row" data-setting={props.item.name} data-kind={kind()}>
      <div class="setting-row__body">
        <div class="setting-row__title-bar">
          <button
            type="button"
            class="setting-row__favorite"
            id={`${id}-favorite`}
            aria-labelledby={`${id}-favorite ${id}-title`}
            aria-label={favorite() ? t('favoriteRemove') : t('favoriteAdd')}
            aria-pressed={favorite() ? 'true' : 'false'}
            onClick={() => toggleFavorite(props.item.name)}
          >
            <Show when={favorite()} fallback={<IconStar class="setting-row__star-icon" />}>
              <IconStarFilled class="setting-row__star-icon" />
            </Show>
          </button>
          <button type="button" class="setting-row__main" aria-haspopup="dialog" onClick={() => props.onOpen(props.item.name)}>
            <span id={`${id}-title`} class="setting-row__title">{title()}</span>
            <Show when={requiresRestart(props.item)}>
              <span class="cw-supporting-text">{t('settingDepthRestart')}</span>
            </Show>
            <Show when={props.showDefault}>
              <span class="cw-supporting-text setting-row__default">
                {t('settingsDefaultValue', { value: defaultDisplay(props.item, locale()) })}
              </span>
            </Show>
            <Show when={lines().length > 0}>
              <span class="cw-supporting-text setting-row__desc" data-multiline={lines().length > 1 ? 'true' : undefined}>
                <For each={lines()}>
                  {(line) => <span class="setting-row__desc-line">{line}</span>}
                </For>
              </span>
            </Show>
          </button>
        </div>

        <Show when={detailChildren().length > 0}>
          <div class="setting-row__detail-links">
            <For each={detailChildren()}>
              {(child) => (
                <button
                  type="button"
                  class="setting-row__detail-link"
                  aria-haspopup="dialog"
                  onClick={() => props.onOpen(child.name)}
                >
                  {t('settingsDetailLinkPrefix')} · {itemTitle(child, locale())}
                </button>
              )}
            </For>
          </div>
        </Show>
      </div>

      <div class="setting-row__control">
        <SettingControl
          item={props.item}
          value={value()}
          disabled={settingEditRestriction(props.item.name, Boolean(props.onValueChange)) !== null}
          size="sm"
          onChange={(next) => {
            if (props.onValueChange) props.onValueChange(next);
            else setSettingValue(props.item.name, next);
          }}
        />
      </div>
    </div>
  );
}
