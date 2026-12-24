import type { components, paths } from './schema.ts';
import { send } from './http.ts';

const path = '/api/v1/web-settings' satisfies keyof paths;

export async function updatePreferences(patch: components['schemas']['WebPreferencesPatch']) {
  return send(new URL(path, location.origin), 'patch', patch);
}
