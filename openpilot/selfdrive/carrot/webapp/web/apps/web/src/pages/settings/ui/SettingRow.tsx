import { createMemo } from 'solid-js';
import { SettingRowFrame } from '@/shared/ui/setting-row';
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
    <SettingRowFrame name={props.item.name} title={title()} kind={kind()} lines={lines()} onOpen={props.onOpen}
      restart={requiresRestart(props.item) ? t('settingDepthRestart') : undefined}
      defaultHint={props.showDefault ? t('settingsDefaultValue', { value: defaultDisplay(props.item, locale()) }) : undefined}
      favorite={{
        selected: favorite(), label: favorite() ? t('favoriteRemove') : t('favoriteAdd'),
        toggle: () => toggleFavorite(props.item.name),
      }}
      linkLabel={t('settingsDetailLinkPrefix')}
      links={detailChildren().map(child => ({ name: child.name, title: itemTitle(child, locale()) }))}>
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
    </SettingRowFrame>
  );
}
