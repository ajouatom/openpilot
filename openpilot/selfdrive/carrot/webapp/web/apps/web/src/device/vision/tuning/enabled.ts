import { apiJson, supportsFeature, updateSetting, type Capabilities } from '@carrot/protocol';

const name = 'OnnxBsdEnabled';
export type Enabled = { value: boolean; version: string };

/** The switch is an ordinary device setting, so it is read and saved like one. */
export async function readEnabled(features: Capabilities | undefined, signal: AbortSignal): Promise<Enabled | undefined> {
  if (!supportsFeature(features, 'settings_snapshot') || !supportsFeature(features, 'update_setting')) return;
  const { values, versions } = await apiJson('get', '/api/v1/settings/snapshot', { signal });
  const version = versions?.[name];
  const value = values[name];
  return version && (value === 0 || value === 1) ? { value: value === 1, version } : undefined;
}

export async function saveEnabled(value: boolean, before: Enabled) {
  const result = await updateSetting({ name, value: value ? 1 : 0, expected_version: before.version });
  return typeof result === 'string' ? result : undefined;
}
