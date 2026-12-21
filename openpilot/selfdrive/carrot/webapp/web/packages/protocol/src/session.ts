export interface SessionCredentials {
  readonly session: string;
  readonly csrf: string;
}

// Callers keep credentials in memory. Never resolve a request against document.baseURI.
export async function sessionFetch(
  path: string,
  { session, csrf }: SessionCredentials,
  method: 'GET' | 'DELETE' | 'POST' = 'GET',
): Promise<Response> {
  if (typeof path !== 'string' || !/^\/api\/v1\/[\w-]+(?:\/[\w-]+)*$/.test(path)
    || (method !== 'GET' && method !== 'DELETE' && method !== 'POST')) {
    throw new TypeError('Invalid session request');
  }
  const valid = (value: string) => typeof value === 'string' && /^[!-~]+$/.test(value);
  if (!valid(session) || (method !== 'GET' && !valid(csrf))) {
    throw new TypeError('Invalid session credentials');
  }
  const headers = new Headers({ Authorization: `Bearer ${session}` });
  if (method !== 'GET') headers.set('X-Carrot-CSRF', csrf);
  return fetch(new URL(path, location.origin), {
    method, headers, mode: 'same-origin', credentials: 'omit',
    cache: 'no-store', redirect: 'error', referrerPolicy: 'no-referrer',
  });
}
