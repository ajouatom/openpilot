import { createSignal } from 'solid-js';
import languages from './languages.json';

export const deviceGroups = [
  { id: 'device', title: 'dvDevice' },
  { id: 'network', title: 'dvNetwork' },
  { id: 'toggles', title: 'dvToggles' },
  { id: 'software', title: 'dvSoftware' },
  { id: 'developer', title: 'dvDeveloper' },
] as const;
export const deviceLanguages = Object.entries(languages).map(([label, value]) => ({ label, value }));
export const networks = [
  { ssid: 'Carrot Lab', connected: true, secure: true, signal: 91 },
  { ssid: 'Garage 5G', connected: false, secure: true, signal: 73 },
  { ssid: 'Guest', connected: false, secure: false, signal: 46 },
];
// Bundle the checkout's training artwork only when the demo imports this fixture.
const steps = import.meta.glob<string>('@artwork/training/step*.png', { eager: true, import: 'default' });
export const trainingPages = Object.keys(steps)
  .sort((a, b) => a.localeCompare(b, 'en', { numeric: true }))
  .map(path => steps[path]);
export const driveFlags = [
  'OpenpilotEnabledToggle',
  'ExperimentalMode',
  'DisengageOnAccelerator',
  'IsLdwEnabled',
  'AlwaysOnDM',
  'RecordFront',
  'RecordAudio',
  'IsMetric',
] as const;
export const developerFlags = [
  'AdbEnabled',
  'SshEnabled',
  'JoystickDebugMode',
  'LongitudinalManeuverMode',
  'AlphaLongitudinalEnabled',
] as const;
const storage = 'cw-web-device-v1';
const defaults = {
  OpenpilotEnabledToggle: true,
  ExperimentalMode: false,
  ExperimentalModeConfirmed: false,
  DisengageOnAccelerator: false,
  IsLdwEnabled: true,
  AlwaysOnDM: false,
  RecordFront: false,
  RecordAudio: false,
  AdbEnabled: false,
  SshEnabled: false,
  JoystickDebugMode: false,
  LongitudinalManeuverMode: false,
  AlphaLongitudinalEnabled: false,
  LongitudinalPersonality: 1,
  LanguageSetting: '',
  calibrated: true,
};
type Device = typeof defaults;

function restore() {
  const state = { ...defaults };
  try {
    const saved = JSON.parse(localStorage.getItem(storage) ?? '{}');
    for (const key of Object.keys(defaults) as (keyof Device)[]) {
      if (typeof saved[key] === typeof defaults[key]) Object.assign(state, { [key]: saved[key] });
    }
  } catch {
    /* Storage blocked or corrupt. */
  }
  state.JoystickDebugMode = false;
  if (![0, 1, 2, 3].includes(state.LongitudinalPersonality)) state.LongitudinalPersonality = 1;
  if (!deviceLanguages.some((lang) => lang.value === state.LanguageSetting)) state.LanguageSetting = '';
  return state;
}

const [devicePreferences, update] = createSignal(restore());
export { devicePreferences };

export function setDevicePreference<K extends keyof Device>(key: K, value: Device[K]) {
  const state = { ...devicePreferences(), [key]: value };
  if (key === 'ExperimentalMode' && value) state.ExperimentalModeConfirmed = true;
  update(state);
  try {
    localStorage.setItem(storage, JSON.stringify(state));
  } catch {
    /* In-memory only. */
  }
}
