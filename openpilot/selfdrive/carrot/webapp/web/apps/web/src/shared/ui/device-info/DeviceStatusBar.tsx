import { For, createUniqueId } from 'solid-js';
import { IconChevronRight } from '@carrot/ui';
import type { DeviceInfoRow } from './DeviceInfoDialog';

export function DeviceStatusBar(props: { title: string; rows: readonly DeviceInfoRow[]; onOpen: () => void }) {
  const id = createUniqueId();
  return (
    <button type="button" class="system-status-bar" aria-labelledby={id + '-values ' + id + '-label'}
      aria-haspopup="dialog" onClick={() => props.onOpen()}>
      <span id={id + '-label'} hidden>{props.title}</span>
      <span id={id + '-values'} class="system-status-strip">
        <For each={props.rows} keyed={row => row.id}>
          {row => (
            <span class="system-status-cell">
              <span class="system-status-label">{row().label}</span>
              <span class="system-status-value">{row().value}</span>
            </span>
          )}
        </For>
      </span>
      <IconChevronRight class="cw-icon cw-icon--sm system-status-bar__chevron" aria-hidden="true" />
    </button>
  );
}
