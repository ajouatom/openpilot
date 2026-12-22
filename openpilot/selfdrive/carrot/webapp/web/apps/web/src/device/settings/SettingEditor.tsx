import { createEffect, createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { popularCopy } from './popularLabels';
import { settingValue, zeroLabel } from './queries';
import { validValue, ValueField, type Value } from './ValueField';

type Result = 'saved' | 'conflict' | 'failed' | 'unknown' | 'historyFailed';
export type SaveSetting = (name: string, value: Value, version: string) => Promise<Result>;
export type SaveUnit = (name: string, index: number, expected: number) => Promise<boolean>;

export function editableSetting(snapshot: SettingsSnapshot, name?: string) {
  if (!name) return;
  const version = snapshot.versions?.[name];
  const current = snapshot.values[name];
  if (!version || !validValue(snapshot.items[name], name, current)) return;
  return { name, version };
}

export function SettingEditor(props: {
  name: string; version: string; snapshot: SettingsSnapshot; title: string; description: string; inline?: boolean;
  suggestion?: { name: string; version: string; value: Value };
  locale: Locale; busy: boolean; save: SaveSetting; saveUnit: SaveUnit;
}) {
  const t = () => copy[props.locale];
  const label = () => props.inline ? props.title : t().draft;
  const [draft, setDraft] = createSignal<{ version: string; value: Value }>();
  const dirty = () => draft()?.version === props.version;
  const [status, setStatus] = createSignal<Result | 'saving' | 'unitFailed' | 'invalid' | 'invalidValue' | 'selected'>();
  const pending = () => props.busy || status() === 'saving';
  // A refresh for a different row should only invalidate drafts whose device version changed.
  createEffect(() => props.version, version => {
    const previous = draft();
    if (!previous || previous.version === version) return;
    setDraft(undefined);
    if (status() !== 'saving') setStatus('conflict');
  });
  let section: HTMLElement | undefined;
  const restoreFocus = () => {
    if (!props.inline) return;
    requestAnimationFrame(() => {
      // A save may finish after the user has already moved to another control.
      if (!section?.isConnected || document.activeElement !== document.body) return;
      section.querySelector<HTMLButtonElement>(
        '[role="switch"], [role="combobox"], [aria-pressed="true"], .cw-number-field__value',
      )?.focus({ preventScroll: true });
    });
  };
  const feedback = () => {
    const key = status();
    if (key === 'selected') return popularCopy[props.locale].selected;
    return key ? t()[key] : '';
  };
  return (
    <section ref={section} class={props.inline ? 'app-prefs-group device-settings__inline' : 'app-prefs-group'}
      data-dirty={props.inline && dirty() ? 'true' : undefined}>
      <Show keyed when={props.version}>{version => {
        const name = props.name;
        const current = props.snapshot.values[name];
        const item = props.snapshot.items[name];
        const value = () => dirty() ? draft()!.value : current;
        const format = (v: Value) => settingValue(props.snapshot, name, props.locale, v);
        const [confirm, setConfirm] = createSignal(false);
        const disabled = () => pending() || !dirty() || props.version !== version;
        const change = (value: Value, suggested = false) => {
          if (pending() || props.version !== version) return;
          const valid = validValue(item, name, value);
          setDraft(valid && value !== current ? { version, value } : undefined);
          if (valid) setStatus(suggested && value !== current ? 'selected' : undefined);
          else setStatus(typeof value === 'number' && !Number.isSafeInteger(value) ? 'invalid' : 'invalidValue');
        };
        const cancel = () => {
          if (disabled()) return;
          setDraft(undefined);
          setStatus(undefined);
          restoreFocus();
        };
        createEffect(() => props.suggestion, suggestion => {
          if (suggestion?.name === name && suggestion.version === version) change(suggestion.value, true);
        });
        const multiplier = async (index: number) => {
          const indices = props.snapshot.unit_indices;
          if (!indices || pending() || props.version !== version) return;
          setStatus('saving');
          const saved = await props.saveUnit(name, index, indices[name] ?? 0);
          setStatus(saved ? undefined : 'unitFailed');
        };
        const submit = async () => {
          if (disabled()) return;
          if (name === 'DriverMonitoringMode' && value() === 1 && !confirm()) {
            setConfirm(true);
            return;
          }
          setConfirm(false);
          setStatus('saving');
          const result = await props.save(name, value(), version);
          if (result !== 'failed') setDraft(undefined);
          setStatus(result);
          restoreFocus();
        };
        return (
          <>
            <div class="app-prefs-group__actions device-settings__editor" role="group" aria-label={label()}>
              <ValueField detail inline={props.inline} name={name} label={label()} snapshot={props.snapshot} locale={props.locale}
                value={value()} original={current} disabled={pending()} change={change}
                onMultiplierChange={props.snapshot.unit_indices ? multiplier : undefined} />
              <Show when={!props.inline}>
                <Button variant="primary" size="sm" disabled={disabled()} onClick={submit}>{t().save}</Button>
              </Show>
            </div>
            <Show when={props.inline && dirty()}>
              <div class="device-settings__commit" role="group" aria-label={props.title}>
                <p class="cw-supporting-text device-settings__draft">
                  <span class="cw-visually-hidden">{t().current} </span>{format(current)}
                  <span aria-hidden="true"> → </span>
                  <span class="cw-visually-hidden"> {t().draft} </span><strong>{format(value())}</strong>
                </p>
                <Button variant="ghost" size="sm" disabled={disabled()} onClick={cancel}>{t().cancel}</Button>
                <Button variant="primary" size="sm" disabled={disabled()} onClick={submit}>{t().save}</Button>
              </div>
            </Show>
            <Show when={!props.inline && value() === 0 && zeroLabel(item, name, props.locale)}>{label =>
              <p class="cw-supporting-text">{label()}</p>
            }</Show>
            <Show when={confirm()}>
              <Dialog open title={props.title} closeLabel={t().close} onClose={() => setConfirm(false)}
                footer={
                  <>
                    <Button variant="secondary" onClick={() => setConfirm(false)}>{t().cancel}</Button>
                    <Button variant="primary" disabled={disabled()} onClick={submit}>{t().apply}</Button>
                  </>
                }>
                <For each={props.description.split('\n')}>{line => <p>{line}</p>}</For>
              </Dialog>
            </Show>
          </>
        );
      }}</Show>
      <Show when={!props.inline || status()}>
        <p class={status() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
      </Show>
    </section>
  );
}
