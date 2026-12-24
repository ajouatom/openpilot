import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';

let sent = false;

// The device has no reliable clock before it gets a network time. As before, each page load
// offers the browser's time once and the device decides whether the difference needs a change.
// The time sync panel reports the result, so a failure here stays silent.
export function syncClockOnce(features: Capabilities | undefined) {
  if (sent || !supportsFeature(features, 'sync_clock')) return;
  sent = true;
  const timezone = Intl.DateTimeFormat().resolvedOptions().timeZone || 'UTC';
  void apiJson('post', '/api/v1/diagnostics/clock', {
    body: { epoch_ms: Date.now(), timezone }, timeoutMs: 15_000,
  }).catch(() => undefined);
}
