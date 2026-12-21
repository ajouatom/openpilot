import { Show } from 'solid-js';

export function ErrorBanner(props: { message: string | null | undefined }) {
  return (
    <Show when={props.message}>
      <p class="intro-error" role="alert">
        {props.message}
      </p>
    </Show>
  );
}
