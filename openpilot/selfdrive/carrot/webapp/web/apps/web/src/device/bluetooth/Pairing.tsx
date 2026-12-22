import { Show, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Labels } from './labels';
import type { Bluetooth } from './session';

export function Pairing(props: { address: string; bt: Bluetooth; t: Labels }) {
  const { bt, address } = props;
  const name = () => bt.status()?.devices.find(device => device.address === address)?.name || address;
  const prompt = () => bt.status()?.prompt;
  const kind = () => prompt()?.kind;
  const input = () => kind() === 'pin' || kind() === 'passkey';
  const actionable = () => input() || kind() === 'confirm' || kind() === 'service';
  const instruction = () => {
    if (kind() === 'display') return props.t.display;
    if (kind() === 'service') return props.t.service;
    return prompt()?.value ? props.t.confirm : props.t.authorize;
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
    <Dialog open class="bt-pairing" title={props.t.bluetoothPair} closeLabel={props.t.cancel} onClose={cancel}
      footer={<>
        <Button size="sm" class="bt-cancel" disabled={bt.busy()} onClick={cancel}>{props.t.cancel}</Button>
        <Show when={actionable()}>
          <Button size="sm" class="bt-answer" variant="primary" disabled={disabled()} onClick={answer}>{props.t.accept}</Button>
        </Show>
      </>}>
      <div class="bt-stack">
        <p class="cw-section-label">{name()}</p>
        <Show when={bt.error()}>{key =>
          <div class="bt-actions">
            <span role="alert">{props.t[key()]}</span>
            <Button size="sm" onClick={bt.refresh}>{props.t.refresh}</Button>
          </div>
        }</Show>
        <Show keyed when={prompt()?.id} fallback={<p role="status"><Spinner size="sm" /> {props.t.pairing}</p>}>
          {_id => {
            // Preserve input across polls, but never carry a PIN to a new challenge.
            onCleanup(clear);
            return (
              <Show when={input()} fallback={
                <div class="bt-stack" role="status">
                  <p>{instruction()}</p>
                  <strong class="cw-section-title">{prompt()?.value}</strong>
                </div>
              }>
                <form onSubmit={event => { event.preventDefault(); answer(); }}>
                  <label class="cw-manual-field">
                    <span>{kind() === 'pin' ? props.t.pin : props.t.passkey}</span>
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
      </div>
    </Dialog>
  );
}
