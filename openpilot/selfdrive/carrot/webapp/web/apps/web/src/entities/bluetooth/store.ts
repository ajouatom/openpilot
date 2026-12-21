import { createMemo, createSignal } from 'solid-js';
import { actions, defaults, gestures, remotes, token, dongles, type DongleId, type Profile, type Remote, type RemoteId } from './model';

type Runtime = 'ready' | 'moving' | 'cruise' | 'stale';
interface DeviceState {
  connected: boolean;
  profile: Profile;
}
interface State {
  enabled: boolean;
  b1: boolean;
  obd: DongleId | null;
  serialPaired: boolean;
  devices: Partial<Record<RemoteId, DeviceState>>;
}

const key = 'cw-web-mock-bluetooth-v1';
const initial: State = {
  enabled: true,
  b1: false, obd: null, serialPaired: false,
  devices: { j6: { connected: true, profile: { ...defaults(remotes[0]), enabled: true } } },
};

// Only these fixtures and known input bindings can be restored. Never import a real device address.
function restore(): State {
  try {
    const saved = JSON.parse(localStorage.getItem(key) ?? 'null');
    if (typeof saved?.enabled !== 'boolean' || !saved.devices) return initial;
    const next: State = { enabled: saved.enabled, b1: saved.b1 === true,
      obd: saved.obd === 'ble' || (saved.obd === 'serial' && saved.serialPaired === true) ? saved.obd : null,
      serialPaired: saved.serialPaired === true, devices: {} };
    for (const remote of remotes) {
      const record = saved.devices[remote.id];
      const profile = record?.profile;
      if (!profile || typeof profile.mapping !== 'object' || !profile.mapping) continue;
      const mapping: Profile['mapping'] = {};
      for (const button of [...remotes[0].keys, 'extra'] as const) {
        for (const gesture of gestures) {
          const name = token(button, gesture);
          const value = profile.mapping[name];
          if (actions.includes(value)) mapping[name] = value;
        }
      }
      next.devices[remote.id] = {
        connected: next.enabled && record.connected === true,
        profile: { profile: profile.profile === 'generic' || profile.profile === 'j6' ? profile.profile : defaults(remote).profile,
          enabled: profile.enabled === true, double: profile.double === true, long: profile.long === true, mapping },
      };
    }
    return next;
  } catch {
    return initial;
  }
}

const [state, setState] = createSignal(restore());
const [runtime, setRuntime] = createSignal<Runtime>('ready');
const [temporary, setTemporary] = createSignal(false);
export { runtime, setRuntime, temporary };

export const bluetoothStatus = createMemo(() => {
  const devices = Object.values(state().devices);
  return {
    enabled: state().enabled,
    pairedCount: devices.length,
    connectedCount: devices.filter((record) => record.connected).length,
    b1Registered: state().b1,
    obdDevice: dongles.find(({ id }) => id === state().obd)?.name ?? null,
    obdId: state().obd,
    serialPaired: state().serialPaired,
    setupAllowed: runtime() === 'ready',
  };
});
export const deviceState = (id: RemoteId) => state().devices[id];
export const canConfigure = () => bluetoothStatus().enabled && bluetoothStatus().setupAllowed;

function commit(next: State): boolean {
  if (!bluetoothStatus().setupAllowed) return false;
  setState(next);
  try {
    localStorage.setItem(key, JSON.stringify(next));
    setTemporary(false);
  } catch {
    setTemporary(true);
  }
  return true;
}

export function toggleRadio(enabled: boolean) {
  const devices = { ...state().devices };
  if (!enabled) {
    for (const { id } of remotes) {
      const paired = devices[id];
      if (paired) devices[id] = { ...paired, connected: false };
    }
  }
  return commit({ ...state(), devices, enabled });
}

export function setAutoConnect(enabled: boolean) {
  return canConfigure() && commit({ ...state(), b1: enabled });
}

export function changeDevice(remote: Remote, action: 'pair' | 'forget' | 'connect' | 'disconnect'): boolean {
  if (!canConfigure()) return false;
  const devices = { ...state().devices };
  const previous = devices[remote.id];
  if (action === 'pair') {
    if (previous) return false;
    devices[remote.id] = { connected: true, profile: defaults(remote) };
  } else {
    if (!previous) return false;
    if (action === 'forget') delete devices[remote.id];
    else devices[remote.id] = { ...previous, connected: action === 'connect' };
  }
  return commit({ ...state(), devices });
}

export function saveProfile(id: RemoteId, profile: Profile): boolean {
  const record = deviceState(id);
  if (!canConfigure() || !record) return false;
  return commit({ ...state(), devices: { ...state().devices, [id]: { ...record, profile } } });
}

export function selectDongle(id: DongleId | null, pin?: string) {
  if (!canConfigure()) return false;
  if (id === 'serial' && !state().serialPaired && pin !== samplePin) return false;
  return commit({ ...state(), obd: id, serialPaired: id === 'serial' || state().serialPaired });
}
export const samplePin = 'DEMO-A';
export function forgetDongle(id: DongleId) {
  return canConfigure() && commit({
    ...state(), obd: state().obd === id ? null : state().obd,
    serialPaired: id === 'serial' ? false : state().serialPaired,
  });
}
