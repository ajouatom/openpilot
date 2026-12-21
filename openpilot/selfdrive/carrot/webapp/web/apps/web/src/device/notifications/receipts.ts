import { createSignal, onCleanup } from 'solid-js';
import type { Job } from '@carrot/protocol';

const storageKey = 'cw-device-job-reads-v1';
// Progress within one phase should not re-alert. A result after a running task should.
const receipt = (job: Job) => JSON.stringify([job.job_id, job.created_at_ms, job.status]);

export function createReceipts() {
  function load(): string[] {
    try {
      const data = JSON.parse(localStorage.getItem(storageKey) ?? '[]');
      if (Array.isArray(data)) return data.filter(item => typeof item === 'string');
    } catch { /* Storage can be unavailable in private browsing. */ }
    return [];
  }
  const [saved, setSaved] = createSignal(new Set(load()));
  function sync(event: StorageEvent) {
    if (event.key === storageKey || event.key === null) setSaved(new Set(load()));
  }
  window.addEventListener('storage', sync);
  onCleanup(() => window.removeEventListener('storage', sync));

  function mark(jobs: readonly Job[]) {
    const current = Array.from(saved());
    // Only opaque identities and phases, never task output or device settings.
    const marked = new Set(jobs.map(receipt));
    const prior = [...new Set([...current, ...load()])].filter(key => !marked.has(key));
    const recent = [...prior, ...marked].slice(-128);
    setSaved(new Set(recent));
    try { localStorage.setItem(storageKey, JSON.stringify(recent)); } catch { /* Tab only. */ }
  }
  return { read: (job: Job) => saved().has(receipt(job)), mark };
}
