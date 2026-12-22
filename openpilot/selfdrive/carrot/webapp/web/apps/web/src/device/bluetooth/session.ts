import { createEffect, createSignal, onCleanup } from 'solid-js';
import {
  apiJson, supportsFeature, type BluetoothChange, type BluetoothStatus, type Capabilities,
} from '@carrot/protocol';

const path = '/api/v1/bluetooth';

function valid(data: BluetoothStatus) {
  return data && typeof data.enabled === 'boolean' && typeof data.available === 'boolean'
    && typeof data.discovering === 'boolean' && Array.isArray(data.devices)
    && data.devices.every(device => device && typeof device.address === 'string' && !!device.address
      && typeof device.name === 'string' && typeof device.paired === 'boolean' && typeof device.connected === 'boolean'
      && (device.b1 === undefined || typeof device.b1 === 'boolean')
      && (!device.config || (device.config.gestures && device.config.mapping)))
    && (data.b1 === undefined || (data.b1 && typeof data.b1.state === 'string' && typeof data.b1.firmware === 'string'
      && [data.b1.selected, data.b1.address].every(value => value === null || (typeof value === 'string' && !!value))))
    && (!data.prompt || (data.pairing && data.prompt.id && ['confirm', 'service', 'pin', 'passkey', 'display'].includes(data.prompt.kind)));
}

export function createBluetooth(features: () => Capabilities) {
  const supported = () => supportsFeature(features(), 'bluetooth_status');
  const writable = () => supportsFeature(features(), 'change_bluetooth');
  const [status, setStatus] = createSignal<BluetoothStatus>();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<'error' | 'changeError'>();
  let current: AbortController | undefined;
  let timer: number | undefined;
  let sending = false;
  let disposed = false;
  let ownLearning: string | undefined;
  let ownPair: string | undefined;
  function abort() {
    window.clearTimeout(timer);
    current?.abort();
  }

  async function request(body?: BluetoothChange): Promise<BluetoothStatus | undefined> {
    if (disposed || !supported() || sending || (body && !writable())) return;
    // A command always supersedes a pending status poll, never another command.
    abort();
    current = new AbortController();
    const { signal } = current;
    sending = !!body;
    setBusy(sending);
    try {
      const data = body
        ? await apiJson('post', path, { body, signal, timeoutMs: 30000 })
        : await apiJson('get', path, { signal });
      if (signal.aborted) return;
      if (!valid(data)) throw new Error();
      if (body?.action === 'learn' && body.enabled) ownLearning = body.address;
      if (body?.action === 'pair') ownPair = body.address;
      if (ownLearning !== data.learning) ownLearning = undefined;
      if (ownPair !== data.pairing) ownPair = undefined;
      setStatus(data);
      setError(undefined);
      if (!document.hidden && (data.pairing || data.discovering || data.learning || data.b1?.address || data.b1?.selected)) {
        timer = window.setTimeout(refresh, data.learning || data.pairing ? 700 : 1500);
      }
      return data;
    } catch {
      if (!signal.aborted) {
        // Do not trap the user in a stale prompt if the adapter went away.
        if (body?.action === 'cancel') setStatus(undefined);
        setError(body ? 'changeError' : 'error');
      }
    } finally {
      if (!signal.aborted) {
        sending = false;
        setBusy(false);
      }
    }
  }

  const refresh = () => { void request(); };
  const visibility = () => {
    if (!document.hidden) refresh();
    else if (!sending) abort();
  };
  document.addEventListener('visibilitychange', visibility);
  createEffect(() => [supported(), writable()], () => {
    abort();
    sending = false;
    setBusy(false);
    setStatus(undefined);
    setError(undefined);
    refresh();
  });
  onCleanup(() => {
    disposed = true;
    abort();
    document.removeEventListener('visibilitychange', visibility);
    // Only end sessions started by this view. Other browsers may be connected.
    if (ownLearning) void apiJson('post', path, {
      body: { action: 'learn', address: ownLearning, enabled: false },
    }).catch(() => {});
    if (ownPair) void apiJson('post', path, {
      body: { action: 'cancel', address: ownPair },
    }).catch(() => {});
  });
  return { status, supported, writable, busy, error, refresh, request };
}

export type Bluetooth = ReturnType<typeof createBluetooth>;
