import { Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import './preference-row.css';

export function PreferenceRow(props: { label: string; help?: string; children: JSX.Element }) {
  return (
    <li class="system-row">
      <span class="system-row__copy">
        <strong class="system-row__title">{props.label}</strong>
        <Show when={props.help}>{(text) => <span class="cw-supporting-text system-row__desc">{text()}</span>}</Show>
      </span>
      {props.children}
    </li>
  );
}
