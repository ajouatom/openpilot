import type { components, paths } from './schema.ts';
import { apiJson, HttpError } from './http.ts';

const path = '/api/v1/settings/value' satisfies keyof paths;
type Patch = components['schemas']['SettingPatch'];
type Receipt = components['schemas']['SavedSetting'];

/** Send once. The caller must refresh the snapshot even when the response is lost. */
export async function updateSetting(patch: Patch): Promise<Receipt | 'conflict' | 'failed' | 'unknown'> {
  try {
    const saved = await apiJson('patch', path, { body: patch });
    if (saved.name !== patch.name || saved.value !== patch.value || typeof saved.version !== 'string'
      || !saved.version || saved.version === patch.expected_version || typeof saved.history_failed !== 'boolean') return 'unknown';
    return saved;
  } catch (error) {
    if (error instanceof HttpError) {
      if (error.status === 409) return 'conflict';
      if (error.status === 400 || error.status === 403) return 'failed';
    }
    return 'unknown';
  }
}
