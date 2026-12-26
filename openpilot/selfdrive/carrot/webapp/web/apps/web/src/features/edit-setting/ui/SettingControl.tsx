import { Show, createMemo } from 'solid-js';
import { NumberField, SegmentedControl, SelectField, Switch } from '@carrot/ui';
import {
  controlKind,
  settingUnits,
  formatSettingValue,
  itemTitle,
  localizedText,
  optionLabels,
  stringChoicesFor,
  type SettingItem,
  type SettingValue,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import './edit-setting.css';

interface SettingControlProps {
  item: SettingItem;
  value: SettingValue;
  onChange: (value: SettingValue) => void;
  disabled?: boolean;
  size?: 'sm' | 'md';
}

/**
 * Maps a real catalog item to a shared control. Option values are encoded the
 * same way as the legacy settings UI: min + index * step (step is 1 for every
 * option-based param in carrot_settings.json).
 */
export function SettingControl(props: SettingControlProps) {
  const units = createMemo(() => settingUnits(props.item));
  const title = createMemo(() => itemTitle(props.item, locale()));
  const kind = createMemo(() => controlKind(props.item));
  const optionEntries = createMemo(() => {
    const labels = optionLabels(props.item, locale());
    const step = props.item.step > 0 ? props.item.step : 1;
    const min = props.item.min ?? 0;
    if (labels.length > 0) {
      return labels.map((label, index) => ({
        value: String(min + index * step),
        label,
      }));
    }
    const max = props.item.max ?? min;
    const items: { value: string; label: string }[] = [];
    for (let v = min; v <= max; v += step) {
      items.push({ value: String(v), label: String(v) });
    }
    return items;
  });

  return (
    <div class="setting-control">
      <Show when={kind() === 'switch'}>
        <Switch
          checked={Number(props.value) !== 0}
          label={title()}
          disabled={props.disabled}
          onChange={(checked) => props.onChange(checked ? 1 : 0)}
        />
      </Show>
      <Show when={kind() === 'segmented'}>
        <SegmentedControl
          ariaLabel={title()}
          value={String(props.value)}
          options={optionEntries()}
          size={props.size}
          disabled={props.disabled}
          onChange={(next) => props.onChange(Number(next))}
        />
      </Show>
      <Show when={kind() === 'select'}>
        <SelectField
          label={title()}
          value={String(props.value)}
          options={optionEntries()}
          disabled={props.disabled}
          onChange={(next) => props.onChange(Number(next))}
        />
      </Show>
      <Show when={kind() === 'string-select'}>
        <SelectField
          label={title()}
          value={String(props.value)}
          options={stringChoicesFor(props.item).map((choice) => ({
            value: choice.value,
            label: localizedText(choice.labels, locale(), choice.value),
          }))}
          disabled={props.disabled}
          onChange={(next) => props.onChange(next)}
        />
      </Show>
      <Show when={kind() === 'number'}>
        <NumberField
          label={title()}
          invalidLabel={t('numberInvalid')}
          decreaseLabel={t('settingsDecrease', { title: title() })}
          increaseLabel={t('settingsIncrease', { title: title() })}
          cancelLabel={t('cancel')}
          applyLabel={t('save')}
          closeLabel={t('close')}
          value={units().display(Number(props.value))}
          min={units().display(props.item.min ?? 0)}
          max={units().display(props.item.max ?? 0)}
          step={units().step}
          multipliers={[1, 2, 5, 10, 50, 100]}
          unit={units().sentinel(Number(props.value)) ? '' : units().unit}
          size={props.size}
          disabled={props.disabled}
          onChange={(next) => {
            const min = props.item.nonzeroMin;
            const raw = units().raw(next);
            props.onChange(min && raw < min && Number(props.value) === min ? 0 : raw);
          }}
        />
      </Show>
      <Show when={kind() === 'readonly'}>
        <span class="setting-control__readonly">{formatSettingValue(props.item, props.value, locale())}</span>
      </Show>
    </div>
  );
}
