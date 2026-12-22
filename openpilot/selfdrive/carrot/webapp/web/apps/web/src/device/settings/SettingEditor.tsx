import { createEffect, createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { popularCopy } from './popularLabels';
import { zeroLabel } from './queries';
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
  name: string; version: string; snapshot: SettingsSnapshot; title: string; description: string;
  suggestion?: { name: string; version: string; value: Value };
  locale: Locale; busy: boolean; save: SaveSetting; saveUnit: SaveUnit;
}) {
  const t = () => copy[props.locale];
  // SettingsView keys this component by name. A save refresh replaces the
  // version-bound draft, but must not discard its verification result.
  const [status, setStatus] = createSignal<Result | 'saving' | 'unitFailed' | 'invalid' | 'invalidValue' | 'selected'>();
  const pending = () => props.busy || status() === 'saving';
  const feedback = () => {
    const key = status();
    if (key === 'selected') return popularCopy[props.locale].selected;
    return key ? t()[key] : '';
  };
  return (
    <section class="app-prefs-group">
      <Show keyed when={props.version}>{version => {
        const name = props.name;
        const current = props.snapshot.values[name];
        const item = props.snapshot.items[name];
        const [draft, setDraft] = createSignal(current);
        const [confirm, setConfirm] = createSignal(false);
        const disabled = () => pending() || draft() === current || props.version !== version;
        const change = (value: Value, suggested = false) => {
          if (pending()) return;
          const valid = validValue(item, name, value);
          setDraft(valid ? value : current);
          if (valid) setStatus(suggested && value !== current ? 'selected' : undefined);
          else setStatus(typeof value === 'number' && !Number.isSafeInteger(value) ? 'invalid' : 'invalidValue');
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
          if (name === 'DriverMonitoringMode' && draft() === 1 && !confirm()) {
            setConfirm(true);
            return;
          }
          setConfirm(false);
          setStatus('saving');
          const result = await props.save(name, draft(), version);
          if (result !== 'failed') setDraft(current);
          setStatus(result);
        };
        return (
          <>
            <div class="app-prefs-group__actions device-settings__editor" role="group" aria-label={t().draft}>
              <ValueField detail name={name} label={t().draft} snapshot={props.snapshot} locale={props.locale}
                value={draft()} original={current} disabled={pending()} change={change}
                onMultiplierChange={props.snapshot.unit_indices ? multiplier : undefined} />
              <Button variant="primary" size="sm" disabled={disabled()} onClick={submit}>{t().save}</Button>
            </div>
            <Show when={draft() === 0 && zeroLabel(item, name, props.locale)}>{label =>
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
      <p class={status() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
    </section>
  );
}
