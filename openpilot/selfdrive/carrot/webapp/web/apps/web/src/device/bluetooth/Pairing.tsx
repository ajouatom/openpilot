import { Show, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, Spinner, Switch } from '@carrot/ui';
import { looksLikeDongle } from './Dongle';
import type { BluetoothChange, BluetoothStatus, RemoteDevice } from '@carrot/protocol';
import type { Labels } from './labels';
import type { Bluetooth } from './session';

/** The part of a session that one pairing needs. The car's comes from the installed server. */
type Source = {
  busy: () => boolean; error: () => ReturnType<Bluetooth['error']>; refresh: () => void;
  status: () => { devices: Pick<RemoteDevice, 'address' | 'name'>[]; prompt?: BluetoothStatus['prompt'] } | undefined;
  request: (body: BluetoothChange) => Promise<unknown>;
};

export function Pairing(props: {
  address: string; bt: Source; t: Labels; openSettings?: boolean; setOpenSettings?: (open: boolean) => void;
}) {
  const { bt, address } = props;
  const name = () => bt.status()?.devices.find(device => device.address === address)?.name || address;
  const prompt = () => bt.status()?.prompt;
  const kind = () => prompt()?.kind;
  const input = () => kind() === 'pin' || kind() === 'passkey';
  const actionable = () => input() || kind() === 'confirm' || kind() === 'service';
  const instruction = () => {
    if (kind() === 'display') return props.t.display;
    if (kind() === 'service') return props.t.service;
    return (prompt()?.value ? props.t.confirm : props.t.authorize).replace('{device}', name());
  };
  const [valid, setValid] = createSignal(false);
  let field: HTMLInputElement | undefined;
  const clear = () => {
    if (field) field.value = '';
    setValid(false);
  };
  onCleanup(clear);
  const cancel = () => {
    if (bt.busy()) return;
    clear();
    void bt.request({ action: 'cancel', address });
  };
  const disabled = () => bt.busy() || !!bt.error() || (input() && !valid());
  const answer = () => {
    const id = prompt()?.id;
    if (!id || disabled() || !actionable()) return;
    const value = input() ? field?.value : 'yes';
    if (!value) return;
    clear();
    void bt.request({ action: 'answer', id, value });
  };
  return (
    <Dialog open class="bt-pairing" title={props.t.bluetoothPair} closeLabel={props.t.close} onClose={cancel}
      footer={<>
        <Button size="sm" variant="secondary" class="bt-cancel" disabled={bt.busy()} onClick={cancel}>{props.t.cancel}</Button>
        <Button size="sm" class="bt-answer" variant="primary" disabled={disabled() || !actionable()}
          onClick={answer}>{props.t.bluetoothPair}</Button>
      </>}>
      <div class="bt-stack">
        <Show when={bt.error()}>{key =>
          <div class="bt-actions">
            <span role="alert">{props.t[key()]}</span>
            <Button size="sm" variant="secondary" onClick={bt.refresh}>{props.t.refresh}</Button>
          </div>
        }</Show>
        <Show keyed when={prompt()?.id} fallback={<p class="cw-supporting-text" role="status"><Spinner size="sm" /> {name()} · {props.t.pairing}</p>}>
          {_id => {
            // Preserve input across polls, but never carry a PIN to a new challenge.
            onCleanup(clear);
            return (
              <Show when={input()} fallback={
                <div class="bt-stack" role="status">
                  <p class="cw-supporting-text">{instruction()}</p>
                  <strong class="cw-section-title">{prompt()?.value}</strong>
                </div>
              }>
                <form onSubmit={event => { event.preventDefault(); answer(); }}>
                  <label class="cw-manual-field">
                    <span>{name()} · {kind() === 'pin' ? props.t.pin : props.t.passkey}</span>
                    <input id="bt-pin" ref={field} type="password" autocomplete="one-time-code" spellcheck={false}
                      inputmode={kind() === 'passkey' ? 'numeric' : 'text'} maxlength={kind() === 'passkey' ? 6 : 16}
                      disabled={bt.busy()}
                      onInput={event => {
                        const value = event.currentTarget.value;
                        setValid(kind() === 'pin' ? value.length > 0 && value.length <= 16 : /^\d{1,6}$/.test(value));
                      }} />
                  </label>
                </form>
              </Show>
            );
          }}
        </Show>
        <Show when={!looksLikeDongle(name()) && props.setOpenSettings}>{change =>
          <div class="bt-toggle">
            <span>{props.t.openSettings}</span>
            <Switch label={props.t.openSettings} checked={!!props.openSettings} onChange={change()} />
          </div>
        }</Show>
      </div>
    </Dialog>
  );
}
