import { createEffect, createMemo, createSignal, onCleanup } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type ObdStatus } from '@carrot/protocol';
import type { View } from './labels';

function valid(data: ObdStatus) {
  return data && typeof data.address === 'string' && typeof data.running === 'boolean'
    && typeof data.connected === 'boolean' && data.values && typeof data.values === 'object'
    && [data.ecus, data.ident, data.quick_ident, data.rows, data.cells,
      data.temperatures, data.deterioration, data.tires].every(Array.isArray)
    && data.ecus.every(item => item && /^[0-9A-F]{3}$/.test(item.ecu) && Array.isArray(item.dids));
}

export function createMonitor(features: () => Capabilities) {
  const supported = () => supportsFeature(features(), 'obd_status');
  const canWatch = () => supportsFeature(features(), 'watch_obd_ecu');
  const canRead = () => supportsFeature(features(), 'request_obd_read');
  const owner = Array.from(crypto.getRandomValues(new Uint8Array(16)), byte => byte.toString(16).padStart(2, '0')).join('');
  const [status, setStatus] = createSignal<ObdStatus>();
  const [error, setError] = createSignal<'error' | 'watchError'>();
  const [view, setView] = createSignal<View>('live');
  const [selected, select] = createSignal('7E4');
  const [paused, pause] = createSignal(false);
  const [visible, setVisible] = createSignal(!document.hidden);
  const active = createMemo(() => !!(status()?.address && status()?.running && status()?.connected));
  const ecus = createMemo(() => status()?.ecus.filter(item => item.dids.length) ?? []);
  const ecu = createMemo(() => ecus().find(item => item.ecu === selected())?.ecu ?? ecus()[0]?.ecu ?? '');
  const target = createMemo(() => canWatch() && view() === 'ecu' && active() ? ecu() : '');
  const visibility = () => setVisible(!document.hidden);
  document.addEventListener('visibilitychange', visibility);
  onCleanup(() => document.removeEventListener('visibilitychange', visibility));

  // Let an in-flight heartbeat settle before releasing it. Queue the next selection
  // behind the release so a delayed write cannot displace a newer selection.
  let settled = Promise.resolve();
  function heartbeat(ecu: string, signal?: AbortSignal) {
    const request = settled.then(() => {
      signal?.throwIfAborted();
      return apiJson('post', '/api/v1/obd/watch', { body: { owner, ecu }, timeoutMs: 5000 });
    });
    settled = request.then(() => {}, () => {});
    return request;
  }
  createEffect(() => [supported(), visible(), paused(), target(), error()] as const,
    ([available, shown, frozen, watch, problem]) => {
      if (!available || !shown || frozen || problem) return;
      const controller = new AbortController();
      const { signal } = controller;
      let timer: number | undefined;
      const poll = async () => {
        try {
          if (signal.aborted) return;
          const next = watch
            ? await heartbeat(watch, signal)
            : await apiJson('get', '/api/v1/obd', { signal });
          if (signal.aborted) return;
          if (!valid(next) || (watch && next.connected && next.watching !== watch)) throw new Error();
          setStatus(next);
          timer = window.setTimeout(poll, !next.address ? 4000 : watch ? 1500 : 1000);
        } catch {
          if (!signal.aborted) setError(watch ? 'watchError' : 'error');
        }
      };
      void poll();
      return () => {
        controller.abort();
        window.clearTimeout(timer);
        if (watch) void heartbeat('');
      };
    });
  const change = (next: View) => {
    if (next === view()) return;
    pause(false);
    setView(next);
    if (error() === 'watchError') setError(undefined);
  };
  const retry = () => setError(undefined);
  return { status, supported, canRead, canWatch, active, view, change, ecus, ecu, select,
    paused, pause, visible, error, retry };
}
