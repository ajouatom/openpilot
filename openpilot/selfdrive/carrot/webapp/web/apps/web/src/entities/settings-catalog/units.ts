import { createSignal } from 'solid-js';
import { settingUnitsFor } from '@/shared/lib/setting-units';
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

export function settingUnits(item: SettingItem) {
  return settingUnitsFor(item, metricUnits());
}

export function requiresRestart(item: SettingItem) {
  return /(?:reboot|restart) required|restart the vehicle/i.test(item.labels.en.descr);
}
