import { For } from 'solid-js';
import type { UploadPreview } from '@carrot/protocol';

/** The files of each segment, closed until someone wants to check them. */
export function SegmentFiles(props: { label: string; items: UploadPreview['segments']; class?: string }) {
  return (
    <details class={props.class}>
      <summary>{props.label}</summary>
      <ul>
        <For each={props.items}>{item => (
          <li><bdi>{item.segment}</bdi><div class="cw-supporting-text">{item.names?.join(' · ')}</div></li>
        )}</For>
      </ul>
    </details>
  );
}
