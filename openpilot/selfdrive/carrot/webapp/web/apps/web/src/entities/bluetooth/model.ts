export const remotes = [
  { id: 'j6', name: 'Yiser-J6', battery: 86, code: '274 163', keys: ['up', 'down', 'left', 'right', 'center', '1', '2'] },
  { id: 'mini', name: 'Mini Remote', battery: 64, code: '518 042', keys: ['up', 'down', 'center'] },
] as const;

export const dongles = [
  { id: 'ble', name: 'ELM327 BLE · FFF0' },
  { id: 'serial', name: 'ELM327 SPP' },
] as const;
export type DongleId = (typeof dongles)[number]['id'];
export const b1Name = 'Carrot-B1';
export type Remote = (typeof remotes)[number];
export type RemoteId = Remote['id'];
export type RemoteKey = Remote['keys'][number] | 'extra';
export const gestures = ['single', 'double', 'long'] as const;
export type Gesture = (typeof gestures)[number];

export const actions = [
  'none', 'accelCruise', 'decelCruise', 'gapAdjustCruise', 'lfaButton', 'cancel',
  'accelCruiseLong', 'decelCruiseLong', 'gapAdjustCruiseLong', 'lfaButtonLong', 'cancelLong',
  'laneLeft', 'laneRight', 'blinkerLeft', 'blinkerRight', 'paddleDecel', 'carrotCruise',
] as const;
export type Action = (typeof actions)[number];
export interface Profile {
  profile: 'j6' | 'generic';
  enabled: boolean;
  double: boolean;
  long: boolean;
  mapping: Record<string, Action>;
}

export function token(key: RemoteKey, gesture: Gesture): string {
  return gesture === 'single' ? key : `${key}@${gesture}`;
}

export function defaults(remote: Remote, profile: Profile['profile'] = remote.id === 'j6' ? 'j6' : 'generic'): Profile {
  return {
    profile, enabled: false, double: false, long: false,
    mapping: profile === 'j6' ? {
      up: 'accelCruise', down: 'decelCruise', left: 'laneLeft', right: 'laneRight',
      center: 'paddleDecel', '1': 'gapAdjustCruise', '2': 'none',
    } : {},
  };
}
