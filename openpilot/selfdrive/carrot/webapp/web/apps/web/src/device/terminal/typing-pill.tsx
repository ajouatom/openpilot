import { Show } from 'solid-js';
import './typing-pill.css';

/** What someone else writes, over the end of the output. */
export function TypingPill(props: { who: string; text: string }) {
  return (
    <Show when={props.text}>{text =>
      <div class="support-typing" aria-hidden="true">
        <span class="system-terminal__dot" />
        <strong>{props.who}</strong>
        <code>{text()}</code>
      </div>
    }</Show>
  );
}
