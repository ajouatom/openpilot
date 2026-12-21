import { createSignal } from 'solid-js';
import type { SettingItem } from './types';

const unitKey = 'cw-web-IsMetric';
function readMetric() {
  try { return localStorage.getItem(unitKey) !== '0'; } catch { return true; }
}
export const [metricUnits, updateMetric] = createSignal(readMetric());
export function setMetricUnits(enabled: boolean) {
  updateMetric(enabled);
  try { localStorage.setItem(unitKey, enabled ? '1' : '0'); } catch { /* In-memory preview. */ }
}

const units: Record<string, string> = {
  percent: '%', speedKph: 'km/h', speedSelected: 'km/h', distanceCm: 'cm', distanceM: 'm',
  timeMs: 'ms', timeSec: 's', timeMin: 'min', degree: 'deg',
};
export function settingUnits(item: SettingItem) {
  const kind = item.displayUnit ?? '';
  let unit = units[kind] ?? '';
  let divisor = 1;
  let precision = 4;
  if (!metricUnits()) {
    if (kind === 'speedKph') { unit = 'mph'; divisor = 1.609344; precision = 2; }
    if (kind === 'speedSelected') unit = 'mph';
    if (kind === 'distanceCm') { unit = 'ft'; divisor = 30.48; }
    if (kind === 'distanceM') {
      const miles = Math.max(Math.abs(item.min ?? 0), Math.abs(item.max ?? 0)) >= 1609.344;
      unit = miles ? 'mi' : 'ft';
      divisor = miles ? 1609.344 : 0.3048;
      precision = miles ? 5 : 3;
    }
  }
  const sentinel = (v: number) => item.unitSentinels?.includes(v) ?? false;
  const display = (v: number) => sentinel(v) || divisor === 1 ? v : Number((v / divisor).toFixed(precision));
  const raw = (v: number) => sentinel(v) || divisor === 1 ? v : Math.round(v * divisor);
  // One foot rounds back to the same whole metre. Move at least one raw unit.
  const step = unit === 'mi' ? 0.01 : divisor < 1 ? display(1) : item.step < 1 ? item.step : 1;
  return { unit, display, raw, sentinel, step };
}

export function requiresRestart(item: SettingItem) {
  return /(?:reboot|restart) required|restart the vehicle/i.test(item.labels.en.descr);
}
