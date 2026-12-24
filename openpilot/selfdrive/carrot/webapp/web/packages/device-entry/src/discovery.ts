import { apiJson, HttpError, supportsFeature, type Capabilities } from '@carrot/protocol';

export async function discover(): Promise<Capabilities | 'offline' | 'incompatible'> {
  try {
    const data = await apiJson('get', '/api/v1/capabilities', {});
    return supportsFeature(data, 'capabilities') ? data : 'incompatible';
  } catch (error) {
    return error instanceof HttpError && error.kind === 'invalid' ? 'incompatible' : 'offline';
  }
}
