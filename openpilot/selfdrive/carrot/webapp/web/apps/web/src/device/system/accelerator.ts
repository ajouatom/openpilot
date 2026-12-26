import { createEffect, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type ModelSnapshot, type paths } from '@carrot/protocol';

const path = '/api/v1/system/models' satisfies keyof paths;
const refreshMs = 30_000;
export type Accelerator = { kind: 'eGPU' | 'Jetson'; connected: boolean };

/** A device remembered from an earlier drive is neither connected nor disconnected. */
export function acceleratorState(data: Pick<ModelSnapshot, 'gpu' | 'jetson_fresh'> | undefined): Accelerator | undefined {
  const gpu = data?.gpu;
  if (gpu?.connected === true || gpu?.active === true || gpu?.loading === true) return { kind: 'eGPU', connected: true };
  if (data?.jetson_fresh === true) return { kind: 'Jetson', connected: true };
  if (gpu?.connected === false && gpu.seen === true) return { kind: 'eGPU', connected: false };
}

export function createAccelerator(features: () => Capabilities | undefined) {
  const [state, setState] = createSignal<Accelerator>();
  createEffect(() => supportsFeature(features(), 'get_models'), supported => {
    setState(undefined);
    if (!supported) return;
    let timer: number | undefined;
    let request: AbortController | undefined;
    const pause = () => {
      window.clearTimeout(timer);
      request?.abort();
    };
    async function refresh() {
      pause();
      if (document.hidden) return;
      const { signal } = request = new AbortController();
      let next: Accelerator | undefined;
      try {
        next = acceleratorState(await apiJson('get', path, { signal, timeoutMs: 6000 }));
      } catch { /* An unanswered check leaves the state unknown. */ }
      if (signal.aborted) return;
      setState(previous => previous?.kind === next?.kind && previous?.connected === next?.connected ? previous : next);
      timer = window.setTimeout(refresh, refreshMs);
    }
    void refresh();
    document.addEventListener('visibilitychange', refresh);
    window.addEventListener('online', refresh);
    return () => {
      pause();
      document.removeEventListener('visibilitychange', refresh);
      window.removeEventListener('online', refresh);
    };
  });
  return state;
}
