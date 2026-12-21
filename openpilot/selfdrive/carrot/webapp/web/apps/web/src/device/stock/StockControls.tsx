import { createSignal, For, Show } from 'solid-js';
import type { StockControl } from '@carrot/protocol';
import { Button, Dialog, SelectField, Switch } from '@carrot/ui';
import { developerFlags, deviceLanguages, driveFlags } from '@/shared/lib/stock-copy';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import type { Labels } from './labels';

const personalities = ['dvAggressive', 'dvStandard', 'dvRelaxed', 'dvMoreRelaxed'] as const;
const fields = {
  device: ['LanguageSetting'],
  toggles: [...driveFlags, 'LongitudinalPersonality'],
  developer: developerFlags,
} as const;
type Field = (typeof fields)[keyof typeof fields][number];

export function StockControls(props: {
  group: keyof typeof fields; controls: StockControl[]; t: Labels; busy: boolean;
  save: (control: StockControl, value: string, confirmed: boolean) => Promise<void>;
}) {
  const title = (key: Field) => key === 'LanguageSetting' ? props.t.dvLanguage
    : key === 'LongitudinalPersonality' ? props.t.dvPersonality : props.t[`dv${key}`];
  const options = (key: Field) => key === 'LanguageSetting' ? deviceLanguages
    : key === 'LongitudinalPersonality'
      ? personalities.map((label, i) => ({ value: String(i), label: props.t[label] })) : undefined;
  const field = (key: Field) => props.controls.find(control => control.key === key);
  const writable = (control?: StockControl) => !!control?.writable && !!control.version;
  return (
    <For each={fields[props.group]}>{key => {
      const [pending, confirm] = createSignal<StockControl>();
      const value = () => field(key)?.value;
      const disabled = () => !writable(field(key)) || props.busy;
      const known = () => options(key)?.some(option => option.value === value()) ?? (value() === '0' || value() === '1');
      const change = (next: string) => {
        const control = field(key);
        if (!control || disabled() || pending()) return;
        if (next === '1' && control.confirm) confirm(control);
        else void props.save(control, next, false);
      };
      return (
        <Row label={title(key)} help={key === 'LanguageSetting' && writable(field(key)) ? props.t.dvPending : undefined}>
          <Show when={known()} fallback={<span class="system-row__side">{props.t.unavailable}</span>}>
            <Show when={options(key)} fallback={
              <Switch label={title(key)} checked={value() === '1'} disabled={disabled()}
                onChange={enabled => change(enabled ? '1' : '0')} />
            }>{choices =>
              <SelectField label={title(key)} value={value()!} options={choices()} disabled={disabled()} onChange={change} />
            }</Show>
          </Show>
          <Show keyed when={pending()}>{control =>
            <Dialog open title={title(key)} closeLabel={props.t.close} onClose={() => confirm(undefined)}
              footer={
                <>
                  <Button variant="secondary" onClick={() => confirm(undefined)}>{props.t.cancel}</Button>
                  <Button variant="primary" disabled={disabled()} onClick={() => {
                    confirm(undefined);
                    void props.save(control, '1', true);
                  }}>{props.t.apply}</Button>
                </>
              }>
              <p>{props.t.confirm.replace('{action}', title(key))}</p>
            </Dialog>
          }</Show>
        </Row>
      );
    }}</For>
  );
}
