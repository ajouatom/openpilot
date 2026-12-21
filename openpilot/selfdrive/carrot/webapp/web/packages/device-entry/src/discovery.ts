import { supportsFeature, type Capabilities, type paths } from '@carrot/protocol';

const capabilities = '/api/v1/capabilities' satisfies keyof paths;
const timeoutMs = 5000;

export async function discover(): Promise<Capabilities | 'offline' | 'incompatible'> {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), timeoutMs);
  try {
    const response = await fetch(new URL(capabilities, location.origin), {
      mode: 'same-origin',
      credentials: 'omit',
      redirect: 'error',
      referrerPolicy: 'no-referrer',
      cache: 'no-store',
      signal: controller.signal,
    });
    if (!response.ok) return 'offline';
    if (response.headers.get('content-type')?.split(';')[0].trim() !== 'application/json') return 'incompatible';
    const data: unknown = await response.json();
    return supportsFeature(data, 'capabilities') ? data as Capabilities : 'incompatible';
  } catch (error) {
    return error instanceof SyntaxError ? 'incompatible' : 'offline';
  } finally {
    clearTimeout(timeout);
  }
}
