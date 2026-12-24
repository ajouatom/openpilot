import {
  canRestore, catalogSignal, controlKind, normalizeSettingValue,
  settingDefault, settingValue, type SettingItem, type SettingValue,
} from '@/entities/settings-catalog';

function allowed(item: SettingItem) {
  return canRestore(item.name) && item.name !== 'DriverMonitoringSessionDisabled'
    && item.name !== 'JetsonLegacyUpdatePending';
}

export function backupSnapshot() {
  const items = catalogSignal()?.items.filter(allowed);
  if (!items?.length) throw new Error('backupUnavailable');
  return Object.fromEntries(items.map(item => [item.name, settingValue(item.name) ?? settingDefault(item)]));
}

function validate(item: SettingItem, raw: unknown) {
  if (!allowed(item) || controlKind(item) === 'readonly') return;
  let value: SettingValue;
  if (typeof item.default === 'string') {
    if (typeof raw !== 'string') return;
    value = raw;
  } else if (controlKind(item) === 'switch' && /^(true|false|on|off|yes|no)$/i.test(String(raw)) && typeof raw !== 'object') {
    value = Number(/^(true|on|yes)$/i.test(String(raw)));
  } else {
    if (typeof raw !== 'number' && !(typeof raw === 'string' && /^-?\d+(\.\d+)?$/.test(raw))) return;
    value = Number(raw);
    if (!Number.isFinite(value) || (Number.isInteger(item.step) && !Number.isSafeInteger(value))) return;
  }
  if (normalizeSettingValue(item,value) === value) return value;
}

export function backupPreview(values: Record<string,unknown>) {
  const items = new Map(catalogSignal()?.items.map(item => [item.name,item]));
  const changes: { item: SettingItem; before: SettingValue; next: SettingValue }[] = [];
  const skipped: string[] = [];
  let same = 0;
  const entries = Object.entries(values);
  if (!entries.length || entries.length > 4096) throw new Error('backupInvalid');
  for (const [name,raw] of entries) {
    const item = items.get(name);
    const next = item && validate(item,raw);
    if (!item || next === undefined) {
      skipped.push(name.slice(0,128));
      continue;
    }
    const before = settingValue(name) ?? settingDefault(item);
    if (before === next) same++;
    else changes.push({item,before,next});
  }
  return { changes, same, skipped };
}
