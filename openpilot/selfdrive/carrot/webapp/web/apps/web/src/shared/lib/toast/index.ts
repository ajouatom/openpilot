import { createSignal, onCleanup } from 'solid-js';

/** One transient message per owning view. A newer message replaces the previous timer. */
export function createToast(durationMs = 2600) {
  const [message, setMessage] = createSignal('');
  let timer: number | undefined;
  function clear() {
    window.clearTimeout(timer);
    timer = undefined;
    setMessage('');
  }
  function show(text: string) {
    window.clearTimeout(timer);
    setMessage(text);
    timer = window.setTimeout(clear, durationMs);
  }
  onCleanup(() => window.clearTimeout(timer));
  return { message, show, clear };
}
