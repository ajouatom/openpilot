import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import { Button, Dialog, SelectField, Switch } from '@carrot/ui';
import type { RemoteConfig, RemoteDevice } from '@carrot/protocol';
import { actions, gestures, j6Mapping, savedActions, type Action, type Gesture } from '@/shared/lib/bluetooth-copy';
import type { Labels } from './labels';
import type { Bluetooth } from './session';

// A list keeps this order. Object keys would move the numbered buttons to the front.
const j6Keys = ['up', 'down', 'left', 'right', 'center', '1', '2'];
const keyLabels = {
  up: 'bluetoothUp', down: 'bluetoothDown', left: 'bluetoothLeft', right: 'bluetoothRight',
  center: 'bluetoothCenter', '1': 'bluetoothOne', '2': 'bluetoothTwo',
} as const;
const presses = { single: 'bluetoothSingle', double: 'bluetoothDouble', long: 'bluetoothLong' } as const;

function defaults(device: RemoteDevice, profile = /yiser.?j6/i.test(device.name) ? 'yiser-j6' : 'generic'): RemoteConfig {
  return {
    name: device.name.slice(0, 80), profile, enabled: false, gestures: { double: false, long: false },
    mapping: profile === 'yiser-j6' ? { ...j6Mapping } : {},
  };
}

export function Editor(props: { device: RemoteDevice; bt: Bluetooth; t: Labels; close: () => void }) {
  const { bt, device } = props;
  const address = device.address;
  const current = () => bt.status()?.devices.find(d => d.address === address && d.paired);
  const [draft, setDraft] = createSignal<RemoteConfig>(device.config ?? defaults(device));
  const [dirty, setDirty] = createSignal(false);
  // A new remote has no stored profile yet. Saving the defaults is what allows learning a key.
  const savable = () => dirty() || !current()?.config;
  const [saved, setSaved] = createSignal(false);
  const [discard, setDiscard] = createSignal(false);
  const [stopFailed, setStopFailed] = createSignal(false);
  const [selected, select] = createSignal('');
  const [learned, setLearned] = createSignal<string[]>([]);
  const learning = () => bt.status()?.learning === address;
  // The device ends a session by itself after two minutes, and the buttons control the car again.
  let started = 0;
  const [expired, setExpired] = createSignal(false);
  const left = () => bt.status() && started ? Math.max(0, Math.ceil(120 - (Date.now() - started) / 1000)) : undefined;
  createEffect(learning, (now, before) => {
    if (before && !now) setExpired(true);
  });
  const receiving = () => learning() && current()?.connected && !bt.error() && !unavailable();
  const token = () => receiving() ? bt.status()?.button : null;
  const base = (value: string) => value.split('@')[0];
  const keys = createMemo(() => [...new Set([
    ...(draft().profile === 'yiser-j6' ? j6Keys : []),
    ...Object.keys(draft().mapping).map(base), ...learned(),
  ])]);
  const key = () => keys().includes(selected()) ? selected() : keys()[0] ?? '';
  const label = (value: string) => props.t[keyLabels[value as keyof typeof keyLabels]] ?? value;
  const press = (kind: Gesture) => key() + (kind === 'single' ? '' : '@' + kind);
  const options = createMemo(() => [
    ...actions, ...savedActions.filter(value => Object.values(draft().mapping).includes(value)),
  ].map(value => ({
    value, label: props.t[`bluetooth${value[0].toUpperCase()}${value.slice(1)}` as `bluetooth${Capitalize<Action>}`],
  })));
  const unavailable = () => !current() || !bt.status()?.available || !bt.status()?.enabled;
  const disabled = () => !!bt.error() || unavailable() || !!bt.status()?.learning || !bt.writable();
  const canLearn = () => !disabled() && current()?.connected && current()?.config && !dirty();
  const learn = async (enabled: boolean) => {
    const after = await bt.request({ action: 'learn', enabled, address });
    setStopFailed(!enabled && (!after || after.learning === address));
    if (enabled && after) started = Date.now();
    setExpired(false);
    return after;
  };
  // Only the daemon can supply new HID tokens. Keep the base button after learning stops.
  createEffect(token, value => {
    if (!value) return;
    const button = base(value);
    setLearned(existing => existing.includes(button) ? existing : [...existing, button]);
    select(button);
  });
  const edit = (changes: Partial<RemoteConfig>) => {
    if (disabled()) return;
    setDraft({ ...draft(), ...changes });
    setDirty(true);
    setSaved(false);
  };
  const reset = (profile: string) => {
    select(profile === 'yiser-j6' ? 'up' : '');
    setLearned([]);
    edit(defaults(device, profile));
  };
  const save = async () => {
    if (disabled() || bt.busy() || !savable()) return;
    const data = await bt.request({ action: 'save', address, config: draft() });
    const stored = data?.devices.find(d => d.address === address)?.config;
    if (stored) {
      setDraft(stored);
      setDirty(false);
      setLearned([]);
      setSaved(true);
    }
  };
  const close = async () => {
    if (bt.busy()) return;
    if (learning() && !stopFailed()) {
      const after = await learn(false);
      if (!after || after.learning === address) return;
    }
    if (dirty()) setDiscard(!discard());
    else props.close();
  };
  return (
    <Dialog open wide class="bt-editor" title={device.name || address} closeLabel={props.t.close} onClose={close}
      footer={<Show when={!discard()} fallback={<>
        <Button size="sm" variant="secondary" onClick={() => setDiscard(false)}>{props.t.cancel}</Button>
        <Button size="sm" variant="danger" onClick={props.close}>{props.t.bluetoothDiscard}</Button>
      </>}>
        <Button size="sm" variant="secondary" onClick={close}>{props.t.close}</Button>
        <Button size="sm" class="bt-save" variant="primary" disabled={!savable() || disabled()} onClick={save}>{props.t.save}</Button>
      </Show>}>
      <Show when={!discard()} fallback={<p class="cw-section-label" role="alert">{props.t.bluetoothDiscardBody}</p>}>
        <div class="bt-stack">
          <Show when={bt.error() || unavailable()}>
            <div class="bt-actions">
              <p role="alert">{props.t[bt.error() ?? 'interrupted']}</p>
              <Button size="sm" variant="secondary" onClick={bt.refresh}>{props.t.refresh}</Button>
            </div>
          </Show>
          <div class="bt-toggle" data-setting="enabled">
            <span class="cw-section-label">{props.t.bluetoothMapping}</span>
            <Switch checked={draft().enabled} label={props.t.bluetoothMapping} disabled={disabled()}
              onChange={enabled => edit({ enabled })} />
          </div>
          <div class="bt-binding-grid">
            <div class="bt-stack">
              <div class="bt-field" data-setting="profile">
                <span class="cw-section-label">{props.t.profile}</span>
                <SelectField label={props.t.profile} value={draft().profile} disabled={disabled()}
                  options={[{ value: 'yiser-j6', label: 'Yiser-J6' }, { value: 'generic', label: props.t.generic }]}
                  onChange={value => { if (value !== draft().profile) reset(value); }} />
              </div>
              <div class="bt-field" data-setting="button">
                <span class="cw-section-label">{props.t.bluetoothButton}</span>
                <Show when={key()} fallback={<p class="cw-supporting-text">{props.t.unknown}</p>}>
                  <SelectField label={props.t.bluetoothButton} value={key()}
                    options={keys().map(value => ({ value, label: label(value) }))} onChange={select} />
                </Show>
              </div>
              <p class="cw-supporting-text">{props.t.bluetoothGestures}</p>
              <Button size="sm" variant="weak" disabled={disabled()} onClick={() => reset(draft().profile)}>
                {props.t.bluetoothDefaults}
              </Button>
            </div>
            <div class="bt-stack">
              <For each={gestures}>{kind => {
                const enabled = () => kind === 'single' || draft().gestures[kind];
                const title = () => props.t[presses[kind]];
                return (
                  <div class="bt-field" data-setting={kind}>
                    <div class="bt-toggle">
                      <span class="cw-section-label">{title()}</span>
                      <Show when={kind !== 'single'}>
                        <Switch label={title()} checked={enabled()} disabled={disabled()}
                          onChange={checked => edit({ gestures: { ...draft().gestures, [kind]: checked } })} />
                      </Show>
                    </div>
                    <SelectField label={[label(key()), title()].filter(Boolean).join(' · ')}
                      options={options()} value={draft().mapping[press(kind)] ?? 'none'}
                      disabled={!key() || !enabled() || disabled()}
                      onChange={action => edit({ mapping: { ...draft().mapping, [press(kind)]: action } })} />
                  </div>
                );
              }}</For>
            </div>
          </div>
          <p class="cw-section-label" role="status">{learned().includes(key()) && !saved() ? props.t.learned : dirty() ? props.t.bluetoothDirty : saved() ? props.t.saved : ''}</p>
          <section class="bt-stack bt-test" aria-label={props.t.learn}>
            <Show when={current() && !current()?.connected}>
              <p role="status" data-bt="disconnected">{props.t.bluetoothDisconnected}</p>
            </Show>
            <Show when={!learning() || receiving()}>
              <p class="cw-supporting-text">{learning() ? props.t.learning + (left() == null ? '' : ' (' + left() + 's)') : props.t.learnHint}</p>
            </Show>
            <Show when={expired() && current()?.config?.enabled}><p role="alert">{props.t.learnExpired}</p></Show>
            <Show when={stopFailed() && learning()}><p role="alert">{props.t.stopError}</p></Show>
            <div class="bt-actions">
              <Button size="sm" variant="secondary" class="bt-learn" disabled={!learning() && !canLearn()}
                onClick={() => void learn(!learning())}>{learning() ? props.t.stop : props.t.learn}</Button>
              <Show when={token()}><output class="cw-section-label">{token()}</output></Show>
            </div>
          </section>
        </div>
      </Show>
    </Dialog>
  );
}
