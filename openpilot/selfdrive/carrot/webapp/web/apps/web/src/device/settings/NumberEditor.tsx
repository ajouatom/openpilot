import { createEffect, createSignal, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, NumberField } from '@carrot/ui';
import { settingUnitsFor } from '@/shared/lib/setting-units';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { popularCopy } from './popularLabels';
import { zeroLabel } from './queries';

type Result = 'saved' | 'conflict' | 'failed' | 'unknown';
export type SaveSetting = (name: string, value: number, version: string) => Promise<Result>;

export function editableNumber(snapshot: SettingsSnapshot, locale: Locale, name?: string) {
  if (!name) return;
  const version = snapshot.versions?.[name];
  const current = snapshot.values[name];
  const { min, max, unit: step, display_unit } = snapshot.items[name];
  if (typeof version !== 'string' || !version || typeof current !== 'number'
    || min == null || max == null || step == null || ![current, min, max, step].every(Number.isSafeInteger)
    || min >= max || current < min || current > max || step <= 0) return;
  const { unit } = settingUnitsFor({ min, max, step, displayUnit: display_unit }, snapshot.is_metric);
  return { name, version, current, min, max, step, unit, zero: zeroLabel(snapshot.items[name], name, locale) };
}

type Field = NonNullable<ReturnType<typeof editableNumber>>;

export function NumberEditor(props: { field: Field; suggestion?: { version: string; value: number }; locale: Locale; save: SaveSetting }) {
  const t = () => copy[props.locale];
  // A read after saving may replace the version. Keep feedback outside the version-bound draft.
  const [status, setStatus] = createSignal<Result | 'saving' | 'invalid' | 'selected'>();
  const pending = () => status() === 'saving';
  const feedback = () => {
    const key = status();
    if (key === 'selected') return popularCopy[props.locale].selected;
    return key ? t()[key] : '';
  };
  return (
    <section class="app-prefs-group">
      <Show keyed when={props.field.version}>{version => {
        const { name, current, min, max, step, unit } = props.field;
        const [draft, setDraft] = createSignal(current);
        const disabled = () => pending() || draft() === current;
        const change = (value: number) => {
          if (pending()) return;
          // The step controls the buttons only. Direct input can restore an off-step original.
          if (!Number.isSafeInteger(value) || value < min || value > max) {
            setDraft(current);
            setStatus('invalid');
            return;
          }
          setDraft(value);
          setStatus(undefined);
        };
        createEffect(() => props.suggestion, suggestion => {
          if (suggestion?.version !== version || pending()) return;
          change(suggestion.value);
          if (suggestion.value !== current && suggestion.value >= min && suggestion.value <= max) setStatus('selected');
        });
        const submit = async () => {
          if (disabled() || props.field.version !== version) return;
          setStatus('saving');
          const result = await props.save(name, draft(), version);
          if (result !== 'failed') setDraft(current);
          setStatus(result);
        };
        return (
          <>
            <div class="app-prefs-group__actions" role="group" aria-label={t().draft}>
              <NumberField label={t().draft} value={draft()} min={min} max={max} step={step}
                unit={props.field.zero && draft() === 0 ? undefined : unit} size="sm"
                decreaseLabel={t().decrease} increaseLabel={t().increase} invalidLabel={t().invalid}
                cancelLabel={t().cancel} applyLabel={t().apply} closeLabel={t().close}
                disabled={pending()} onChange={change} />
              <Button variant="primary" size="sm" disabled={disabled()} onClick={submit}>{t().save}</Button>
            </div>
            <Show when={props.field.zero && draft() === 0}><p class="cw-supporting-text">{props.field.zero}</p></Show>
          </>
        );
      }}</Show>
      <p class={status() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
    </section>
  );
}
