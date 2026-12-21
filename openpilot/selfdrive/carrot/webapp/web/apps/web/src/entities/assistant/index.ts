import { createSignal } from 'solid-js';

export const grants = ['settings', 'drive', 'tools'] as const;
export type Grant = (typeof grants)[number];
const blank = () => ({ settings: false, drive: false, tools: false });
export const scenarios = {
  parked: 'asParked', moving: 'asMoving', engaged: 'asEngaged', offline: 'asOffline',
} as const;
export const commands = {
  find: ['asFind', null], read: ['asRead', 'settings'], write: ['asWrite', 'settings'],
  speed: ['asSpeed', 'drive'], lane: ['asLane', 'drive'],
  panel: ['asPanel', 'tools'], upload: ['asUpload', 'tools'], restart: ['asRestart', 'tools'],
} as const;
export type Command = keyof typeof commands;
export const lifetime = 300;

// In-memory only. A pending code never replaces the active session until approved.
export const [session, setSession] = createSignal<'none' | 'screen' | 'linked' | 'expired'>('none');
export const [scenario, setScenario] = createSignal<keyof typeof scenarios>('parked');
export const [device, setDevice] = createSignal(blank());
export const [account, setAccount] = createSignal(blank());
export const [pending, setPending] = createSignal(blank());
export const [deadline, setDeadline] = createSignal(0);
export const [listener, setListener] = createSignal(true);
export const [acceleration, setAcceleration] = createSignal(200);
export const [speed, setSpeed] = createSignal(80);
export const canGrant = () => scenario() === 'parked' || scenario() === 'offline';

export function startPair() {
  if (scenario() === 'offline') return;
  setPending({ ...account() });
  setDeadline(Date.now() + lifetime * 1000);
}

export function finishPair(screenOnly: boolean) {
  if (deadline() <= Date.now() || scenario() === 'offline') return;
  setAccount(screenOnly ? blank() : pending());
  setSession(screenOnly ? 'screen' : 'linked');
  setDeadline(0);
}

export function endSession(expired: boolean) {
  if (!expired) setDevice(blank());
  setAccount(blank());
  setSession(expired ? 'expired' : 'none');
  setDeadline(0);
}

export function check(command: Command, chat: boolean) {
  const grant = commands[command][1];
  if (chat) {
    if (scenario() === 'offline') return 'asRetry';
    if (session() !== 'linked' && session() !== 'screen') return 'asNeedPair';
    if (grant && !account()[grant]) return 'asNeedScope';
  } else if (!listener()) return 'asNeedListener';
  if (grant && !device()[grant]) return 'asNeedDevice';
  if (grant === 'drive' && scenario() !== 'engaged') return 'asNeedDrive';
  if ((command === 'restart' || command === 'upload') && !canGrant()) return 'asParkFirst';
  return null;
}

export function simulate(command: Command, chat: boolean) {
  const blocked = check(command, chat);
  if (blocked) return blocked;
  switch (command) {
    case 'find': return 'asFound';
    case 'read': return 'asValue';
    case 'write': setAcceleration(240); return 'asValue';
    case 'speed': setSpeed(90); return 'asSpeedResult';
    case 'lane': return 'asLaneResult';
    case 'panel': return 'asPanelResult';
    case 'upload': return 'asUploadResult';
    case 'restart': return 'asRestartResult';
  }
}
