import type { components, paths } from './schema.ts';

const path = '/api/v1/settings/value' satisfies keyof paths;
type Patch = components['schemas']['SettingPatch'];
type Receipt = components['schemas']['SavedSetting'];

/** Send once. The caller must refresh the snapshot even when the response is lost. */
export async function updateSetting(patch: Patch): Promise<Receipt | 'conflict' | 'failed' | 'unknown'> {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 5000);
  try {
    const response = await fetch(new URL(path, location.origin), {
      method: 'PATCH', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(patch),
      mode: 'same-origin', credentials: 'omit', redirect: 'error', cache: 'no-store',
      referrerPolicy: 'no-referrer', signal: controller.signal,
    });
    if (response.status === 409) return 'conflict';
    if (response.status === 400 || response.status === 403) return 'failed';
    if (!response.ok) return 'unknown';
    const saved: Receipt = await response.json();
    if (saved.name !== patch.name || saved.value !== patch.value || typeof saved.version !== 'string'
      || !saved.version || saved.version === patch.expected_version) return 'unknown';
    return saved;
  } catch {
    return 'unknown';
  } finally {
    clearTimeout(timer);
  }
}
