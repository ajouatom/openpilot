import type { components, paths } from './schema.ts';

const path = '/api/v1/web-settings' satisfies keyof paths;

export async function updatePreferences(patch: components['schemas']['WebPreferencesPatch']) {
  return fetch(new URL(path, location.origin), {
    method: 'PATCH',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(patch),
    mode: 'same-origin', credentials: 'omit',
    cache: 'no-store', redirect: 'error', referrerPolicy: 'no-referrer',
  });
}
