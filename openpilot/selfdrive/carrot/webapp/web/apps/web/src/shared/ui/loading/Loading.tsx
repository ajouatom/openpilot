import { Show, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import './loading.css';

const LOADING_DELAY_MS = 200;

/** Mount the indicator only for sustained waits. Disposing the fallback cancels its timer. */
export function LoadingDelay(props: { children: JSX.Element }) {
  const [visible, setVisible] = createSignal(false);
  onSettled(() => {
    const timer = window.setTimeout(() => setVisible(true), LOADING_DELAY_MS);
    return () => window.clearTimeout(timer);
  });
  return <Show when={visible()}>{props.children}</Show>;
}

export function LoadingRegion(props: { label: string; title?: string; children: JSX.Element }) {
  return (
    <LoadingDelay>
      <div class="page-loading">
        <Show when={props.title}>
          <header class="cw-page-head">
            <h1 class="cw-page-head__title">{props.title}</h1>
          </header>
        </Show>
        <p class="cw-supporting-text" role="status">{props.label}</p>
        <div aria-busy="true">{props.children}</div>
      </div>
    </LoadingDelay>
  );
}
