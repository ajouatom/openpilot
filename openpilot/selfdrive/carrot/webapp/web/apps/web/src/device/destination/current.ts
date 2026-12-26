import { createEffect, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';

/** Name of the place the device is set to, for the drive tools. Unknown reads as none. */
export function createCurrentDestination(features: () => Capabilities | undefined) {
  const [name, setName] = createSignal<string>();
  let request: AbortController | undefined;
  async function refresh() {
    if (document.hidden || !supportsFeature(features(), 'read_destination')) return;
    request?.abort();
    const { signal } = request = new AbortController();
    try {
      const state = await apiJson('get', '/api/v1/navigation/destination', { signal });
      if (!signal.aborted) setName(state?.destination?.place_name?.trim() || undefined);
    } catch {
      if (!signal.aborted) setName(undefined);
    }
  }
  createEffect(features, () => {
    void refresh();
    // A route can also end on the device or in another browser.
    document.addEventListener('visibilitychange', refresh);
    return () => {
      document.removeEventListener('visibilitychange', refresh);
      request?.abort();
    };
  });
  return { name, refresh };
}
