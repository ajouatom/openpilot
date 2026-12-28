import { For, Show, createSignal, onCleanup } from 'solid-js';
import { Button, Spinner } from '@carrot/ui';
import type { BluetoothChange, RemoteDevice } from '@carrot/protocol';
import { ConfirmDialog } from '../ConfirmDialog';
import { LegacyError, changeLegacy, readLegacy } from '../legacy';
import { AUDIO_SINK, carDevices, type CarDevice } from './car';
import type { Labels } from './labels';
import { Pairing } from './Pairing';
import type { Bluetooth } from './session';

const api = '/api/bluetooth';
const kinds = {
  RequestConfirmation: 'confirm', RequestAuthorization: 'confirm', AuthorizeService: 'service',
  RequestPinCode: 'pin', RequestPasskey: 'passkey', DisplayPinCode: 'display', DisplayPasskey: 'display',
} as const;
type State = {
  available: boolean; error?: string; devices: CarDevice[]; adapters: { discovering: boolean }[];
  car?: { address: string }; pair?: { state: string; address?: string; error?: string };
  prompt?: { id: string; kind: keyof typeof kinds; value: string } | null;
};

/** Finds, pairs and picks the car's speaker. The installed server does all of it, so one side owns the pairing. */
export function CarMode(props: { t: Labels; bt: Bluetooth; disabled: boolean }) {
  const [state, setState] = createSignal<State>();
  const [busy, setBusy] = createSignal(false);
  const [preparing, setPreparing] = createSignal(false);
  const [error, setError] = createSignal('');
  const [offline, setOffline] = createSignal('');
  const [removing, setRemoving] = createSignal<CarDevice>();
  const controller = new AbortController();
  const { signal } = controller;
  let timer: number | undefined;
  let pick: string | undefined;
  const reason = (problem: unknown) => problem instanceof LegacyError && problem.kind !== 'off' && problem.message
    ? problem.message : props.t.carOff;

  async function refresh(): Promise<void> {
    const next = await readLegacy<State>(api, signal);
    if (signal.aborted) return;
    setState(next);
    // Wait for the answer to Pair, not for the paired flag: BlueZ sets the flag before it knows the car's services.
    if (!pick || next.pair?.address !== pick) return;
    const address = pick;
    if (next.pair.state === 'paired') {
      pick = undefined;
      await changeLegacy(api + '/car-select', { address }, signal);
      return refresh();
    }
    if (next.pair.state !== 'pairing') pick = undefined;
  }
  async function poll() {
    try {
      await refresh();
      if (!signal.aborted) setOffline('');
    } catch (problem) {
      if (!signal.aborted) setOffline(reason(problem));
    } finally {
      if (!signal.aborted) timer = window.setTimeout(poll, 1000);
    }
  }
  void poll();
  onCleanup(() => {
    controller.abort();
    window.clearTimeout(timer);
    if (pick) void changeLegacy(api + '/cancel').catch(() => {});
    // The OBD dongle gets the radio back.
    void changeLegacy('/api/virtual-shift/search-end').catch(() => {});
  });

  async function run(action: () => Promise<unknown>) {
    if (busy()) return;
    setBusy(true);
    setError('');
    try {
      await action();
      await refresh();
    } catch (problem) {
      if (!signal.aborted) setError(reason(problem));
    } finally {
      if (!signal.aborted) setBusy(false);
    }
  }
  // A BLE dongle keeps the radio's BR/EDR off, and a car has nothing else.
  async function prepare() {
    setPreparing(true);
    try {
      await changeLegacy('/api/virtual-shift/search', {}, signal);
    } finally {
      if (!signal.aborted) setPreparing(false);
    }
  }
  const scan = () => run(async () => {
    await prepare();
    await changeLegacy(api + '/scan', {}, signal);
  });
  const use = (device: CarDevice) => run(async () => {
    const { address } = device;
    if (device.paired) return changeLegacy(api + '/car-select', { address }, signal);
    await prepare();
    await changeLegacy(api + '/pair', { address }, signal);
    pick = address;
  });
  const forget = () => {
    const device = removing();
    setRemoving(undefined);
    if (device) void run(() => props.bt.request({ action: 'forget', address: device.address }));
  };

  const disabled = () => props.disabled || busy() || !state()?.available;
  const discovering = () => !!state()?.adapters.some(adapter => adapter.discovering);
  const car = () => state()?.car?.address;
  const picked = () => car() && [state()?.devices.find(device => device.address === car())?.name, car()].filter(Boolean).join(' · ');
  const pairing = () => state()?.pair?.state === 'pairing' ? state()?.pair?.address : undefined;
  const failed = () => ['error', 'cancelled'].includes(state()?.pair?.state ?? '') && state()?.pair?.error;
  const meta = (device: CarDevice) => [
    device.connected ? props.t.bluetoothConnected : device.paired && props.t.carPaired,
    device.address === car() ? props.t.carTag : device.uuids.includes(AUDIO_SINK) && props.t.carHint,
  ].filter(Boolean).join(' · ');
  // The pairing dialog of the remotes, on the installed server's prompt.
  const source = {
    busy, error: () => undefined, refresh: () => void run(async () => {}),
    status: () => {
      const prompt = state()?.prompt;
      return {
        devices: (state()?.devices ?? []) as Pick<RemoteDevice, 'address' | 'name'>[],
        prompt: prompt && { id: prompt.id, kind: kinds[prompt.kind], value: prompt.value },
      };
    },
    request: (body: BluetoothChange) => run(() => body.action === 'answer'
      ? changeLegacy(api + '/answer', { id: body.id, value: body.value === 'yes' ? true : body.value }, signal)
      : changeLegacy(api + '/cancel', {}, signal)),
  };
  return (
    <section class="bt-stack bt-panel" data-bt="car" aria-labelledby="bt-car">
      <div class="bt-actions bt-scan">
        <h2 class="cw-section-title" id="bt-car">{props.t.carTitle}</h2>
        <Button size="sm" variant="primary" class="bt-car-scan" disabled={disabled() || discovering()} onClick={() => void scan()}>
          {props.t.bluetoothScan}
        </Button>
      </div>
      <ol class="bt-steps cw-supporting-text"><For each={props.t.carSteps}>{step => <li>{step}</li>}</For></ol>
      <p class="cw-supporting-text">{props.t.carSearch} {props.t.carCaution}</p>
      <p class="cw-section-label" role="status">{picked() ? props.t.carTag + ': ' + picked() : props.t.carNone}</p>
      <Show when={preparing() || discovering()}>
        <div class="bt-actions cw-supporting-text" role="status"><Spinner size="sm" />{preparing() ? props.t.carPreparing : props.t.scanning}</div>
      </Show>
      <Show when={error() || offline() || failed()}>{text => <p role="alert">{text()}</p>}</Show>
      <For each={carDevices(state()?.devices ?? [])} keyed={device => device.address}>{device => {
        const name = () => device().name || device().address;
        const active = () => device().address === car();
        const label = () => active() ? props.t.dongleOff : props.t.carUse;
        return (
          <div class="bt-device bt-actions bt-scan" data-car={active() ? 'selected' : 'found'} data-address={device().address}>
            <span class="cw-section-label">{name()}</span>
            <Show when={meta(device())}>{text => <span class="cw-supporting-text">{text()}</span>}</Show>
            <div class="bt-actions">
              <Button size="sm" variant="secondary" class="bt-car-use" disabled={disabled()} aria-label={label() + ' · ' + name()}
                onClick={() => void (active() ? run(() => changeLegacy(api + '/car-forget', {}, signal)) : use(device()))}>{label()}</Button>
              <Show when={device().paired}>
                <Button size="sm" variant="weak" class="bt-forget" disabled={disabled()} aria-haspopup="dialog"
                  aria-label={props.t.remove + ' · ' + name()} onClick={() => setRemoving(device())}>{props.t.remove}</Button>
              </Show>
            </div>
          </div>
        );
      }}</For>
      <Show keyed when={pairing()}>{address =>
        <Pairing address={address} bt={source} t={props.t} />
      }</Show>
      <ConfirmDialog class="bt-confirm-car" open={!!removing()} title={props.t.remove} body={props.t.carForget}
        confirmLabel={props.t.remove} cancelLabel={props.t.cancel} closeLabel={props.t.close}
        disabled={disabled()} onConfirm={forget} onClose={() => setRemoving(undefined)} />
    </section>
  );
}
