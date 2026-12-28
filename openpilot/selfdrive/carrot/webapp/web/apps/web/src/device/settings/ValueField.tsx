import { createMemo, Show, untrack } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { NumberField, SegmentedControl, SelectField, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { fitsSettingSegments } from '@/shared/lib/setting-controls';
import { copy } from './labels';
import { settingUnits, settingValue, valueGuide } from './queries';

export type Value = SettingsSnapshot['values'][string];
type Item = SettingsSnapshot['items'][string];
// Only for a field whose step size is not kept on the device.
const multipliers = [1, 2, 5, 10, 50, 100];

function languages(original: Value) {
  return ['auto', 'en', 'ko', original === 'zh-Hans' ? 'zh-Hans' : 'zh-CHS'];
}

// Suggestions and direct input must obey the same domain as the controls.
// A numeric step is a button increment, not a restriction on integer input.
export function validValue(item: Item, name: string, value: Value) {
  if (name === 'SoundLanguageSetting') return typeof value === 'string' && languages(value).includes(value);
  const { min, max, unit, nonzero_min } = item;
  if (typeof value !== 'number' || typeof item.default !== 'number' || min == null || max == null || unit == null
    || ![value, min, max, unit].every(Number.isSafeInteger) || min >= max || unit <= 0) return false;
  if (item.options) return value >= min && value <= max && (value - min) % unit === 0;
  return value === item.default || item.unit_sentinels.includes(value)
    || (value >= min && value <= max && (value === 0 || nonzero_min == null || value >= nonzero_min));
}

export function isSettingSwitch(item: Item) {
  return !item.options && (item.control === 'toggle' || (item.min === 0 && item.max === 1));
}

/** The control that suits a setting. It is built once, so its item must not change while it is on screen. */
export function ValueField(props: {
  name: string; label: string; snapshot: SettingsSnapshot; locale: Locale; disabled: boolean;
  value: Value; change: (value: Value) => void; onMultiplierChange?: (index: number) => void;
}) {
  // Inside the markup every new reading would rebuild the control and drop the focus.
  const field = untrack(() => control(props));
  return <div class="setting-control">{field}</div>;
}

function control(props: Parameters<typeof ValueField>[0]) {
  const item = props.snapshot.items[props.name];
  const { min, max, nonzero_min } = item;
  const step = item.unit || 1;
  const t = () => copy[props.locale];
  const language = props.name === 'SoundLanguageSetting';
  const shortRange = !item.display_unit && min != null && max != null && step === 1
    && max - min >= 2 && max - min <= 4 && typeof item.default === 'number' && item.default >= min;
  const guided = !isSettingSwitch(item) && !!valueGuide(item, 'ko');
  if (language || item.options || guided || shortRange) {
    const values = language ? languages(props.value)
      : Array.from({ length: 1 + ((max ?? 0) - (min ?? 0)) / step }, (_, i) => (min ?? 0) + i * step);
    // The list stays the same while its labels follow the language. A new list would drop the focus.
    const options = values.map(value => ({
      value: String(value), get label() { return settingValue(props.snapshot, props.name, props.locale, value); },
    }));
    // Keep long labels in a listbox, including after changing the page language.
    const compact = !language && !guided && values.length >= 2
      && (item.options ? fitsSettingSegments(Object.values(item.options)) : !!shortRange);
    const change = (value: string) => props.change(language ? value : Number(value));
    const selected = () => language && (props.value === 'zh-CHS' || props.value === 'zh-Hans')
      ? String(values.at(-1)) : String(props.value);
    return (
      <Show when={compact} fallback={
        <SelectField label={props.label} options={options} value={selected()} disabled={props.disabled}
          onChange={change} />
      }>
        <SegmentedControl size="sm" ariaLabel={props.label} options={options} value={String(props.value)}
          disabled={props.disabled} onChange={change} />
      </Show>
    );
  }
  if (isSettingSwitch(item)) {
    return <Switch label={props.label} checked={props.value === 1} disabled={props.disabled}
      onChange={checked => props.change(checked ? 1 : 0)} />;
  }
  if (min == null || max == null) return null;
  const units = createMemo(() => settingUnits(item, props.snapshot.is_metric));
  const lower = typeof item.default === 'number' ? Math.min(min, item.default) : min;
  const change = (value: number) => {
    const raw = units().raw(value);
    // A zero default is adjacent to the first permitted nonzero value.
    const nonzero = nonzero_min ?? (lower === 0 ? min : 0);
    props.change(Number.isSafeInteger(raw) && raw > 0 && raw < nonzero ? (props.value === nonzero ? 0 : nonzero) : raw);
  };
  return (
    <NumberField label={props.label} size="sm" disabled={props.disabled} onChange={change}
      value={units().display(Number(props.value))} min={units().display(lower)} max={units().display(max)}
      step={units().converted ? units().step : step} unit={units().sentinel(Number(props.value)) ? undefined : units().unit}
      multipliers={props.onMultiplierChange ? props.snapshot.unit_cycle ?? undefined : multipliers}
      multiplierIndex={props.onMultiplierChange ? props.snapshot.unit_indices?.[props.name] ?? 0 : undefined}
      onMultiplierChange={props.onMultiplierChange}
      decreaseLabel={t().decrease.replace('{title}', () => props.label)} increaseLabel={t().increase.replace('{title}', () => props.label)}
      invalidLabel={t().invalid} cancelLabel={t().cancel} applyLabel={t().save} closeLabel={t().close} />
  );
}
