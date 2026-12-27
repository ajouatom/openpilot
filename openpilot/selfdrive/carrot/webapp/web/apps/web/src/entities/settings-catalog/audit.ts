import { sha256Hex } from './sha256';
import type { SettingChangeRecord, SettingValue } from './types';

const genesis = '0'.repeat(64);
const baselineKey = 'cw-setting-baseline-v1';
const maxRecords = 1000;

function digest(entry: SettingChangeRecord) {
  // Match the server's canonical sort order. The mock has no engaged signal.
  return sha256Hex(JSON.stringify({
    engaged: null, name: entry.name, next: entry.next, prev: entry.previous,
    prev_hash: entry.prev_hash, source: entry.source, ts: entry.ts,
  }));
}

export function appendChanges(current: SettingChangeRecord[], additions: SettingChangeRecord[]) {
  // Like the device, relink only when the retention window advances.
  const trim = current.length + additions.length > maxRecords;
  const base = trim ? [] : current;
  const records = trim ? [...additions, ...current].slice(0, maxRecords) : additions;
  let previous = base[0]?.hash ?? genesis;
  const linked = records.slice().reverse().map((entry) => {
    const record = { ...entry, prev_hash: previous };
    record.hash = previous = digest(record);
    return record;
  });
  return [...linked.reverse(), ...base];
}

export function verifyChanges(history: SettingChangeRecord[]) {
  let previous = genesis;
  let checked = 0;
  for (const record of history.slice().reverse()) {
    if (record?.prev_hash !== previous || record.hash !== digest(record)) {
      return { valid: false, checked, broken_at: checked };
    }
    previous = record.hash;
    checked++;
  }
  return { valid: true, checked, broken_at: null };
}

export function fingerprint(values: Record<string, SettingValue>) {
  const names = Object.keys(values).sort();
  const digest = sha256Hex(JSON.stringify(values, names));
  return { fingerprint: digest.slice(0, 8), digest, count: names.length };
}

export interface Baseline {
  fingerprint: string;
  ts: number;
  values: Record<string, SettingValue>;
}

export function saveBaseline(values: Record<string, SettingValue>): Baseline | null {
  const record = { fingerprint: fingerprint(values).fingerprint, ts: Math.floor(Date.now() / 1000), values };
  try {
    localStorage.setItem(baselineKey, JSON.stringify(record));
    return record;
  } catch { return null; }
}

export function readBaseline(values: Record<string, SettingValue>): Baseline | null {
  try {
    const saved = localStorage.getItem(baselineKey);
    if (!saved) return saveBaseline(values);
    const baseline = JSON.parse(saved) as Baseline;
    return Number.isFinite(baseline.ts) && Number.isFinite(new Date(baseline.ts * 1000).getTime()) &&
      baseline.fingerprint === fingerprint(baseline.values).fingerprint
      ? baseline : null;
  } catch { return null; }
}
