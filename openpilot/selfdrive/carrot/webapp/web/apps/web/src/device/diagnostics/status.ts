import { createEffect, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';
import { restoredToken } from '../assistant/session';

// A value stays undefined while loading. Null means that the device could not confirm it.
type Remote = 'off' | number;
export type Statuses = {
  bluetooth?: Remote | null;
  assistant?: 'disconnected' | 'pending' | 'linked' | 'screen' | 'expired' | null;
  ssh?: number | null;
  mapbox?: boolean | null;
  destination?: string | null;
};
const refreshMs = 4000;

const readers = {
  bluetooth: ['bluetooth_status', async (signal: AbortSignal) => {
    const data = await apiJson('get', '/api/v1/bluetooth', { signal });
    if (typeof data?.enabled !== 'boolean' || !Array.isArray(data.devices)) return null;
    return data.enabled ? data.devices.filter(device =>
      device.paired && device.connected && !device.b1 && device.address !== data.obd_address).length : 'off';
  }],
  ssh: ['read_ssh_keys', async (signal: AbortSignal) => {
    const data = await apiJson('get', '/api/v1/ssh-keys', { signal });
    return Number.isSafeInteger(data?.key_count) && data.key_count >= 0 ? data.key_count : null;
  }],
  mapbox: ['read_mapbox', async (signal: AbortSignal) => {
    const data = await apiJson('get', '/api/v1/mapbox/tokens', { signal });
    return typeof data?.public?.configured === 'boolean' && typeof data.secret?.configured === 'boolean'
      ? data.public.configured || data.secret.configured : null;
  }],
  destination: ['read_destination', async (signal: AbortSignal) => {
    const data = await apiJson('get', '/api/v1/navigation/destination', { signal });
    return data?.destination?.place_name?.trim() || null;
  }],
} as const;

async function assistant(signal: AbortSignal): Promise<Statuses['assistant']> {
  const browser_token = restoredToken();
  if (!browser_token) return 'disconnected';
  const reply = await apiJson('post', '/api/v1/assistant/connection', {
    signal, timeoutMs: 15000, body: { action: 'inspect', browser_token },
  });
  const status = reply?.status;
  return status === 'pending' || status === 'linked' || status === 'screen' || status === 'expired' ? status : null;
}

export function createStatuses(features: () => Capabilities) {
  const [values, setValues] = createSignal<Statuses>({});

  createEffect(features, capabilities => {
    const visit = new AbortController();
    const { signal } = visit;
    let timer: number | undefined;
    const put = (next: Statuses) => { if (!signal.aborted) setValues(now => ({ ...now, ...next })); };
    setValues({});

    async function refresh() {
      clearTimeout(timer);
      await Promise.all(Object.entries(readers).map(async ([key, [feature, read]]) => {
        if (!supportsFeature(capabilities, feature)) return;
        put({ [key]: await read(signal).catch(() => null) });
      }));
      if (signal.aborted || document.hidden) return;
      clearTimeout(timer);
      timer = window.setTimeout(refresh, refreshMs);
    }
    // The session check goes through the relay, so only repeat it when the page returns.
    async function inspect() {
      if (supportsFeature(capabilities, 'assistant_connection')) {
        put({ assistant: await assistant(signal).catch(() => null) });
      }
    }
    function visibility() {
      clearTimeout(timer);
      if (document.hidden) return;
      void refresh();
      void inspect();
    }
    document.addEventListener('visibilitychange', visibility, { signal });
    visibility();
    return () => {
      visit.abort();
      clearTimeout(timer);
    };
  });

  // A panel reports its own change, so its row does not wait for the next read.
  return { values, report: (next: Statuses) => setValues(now => ({ ...now, ...next })) };
}
