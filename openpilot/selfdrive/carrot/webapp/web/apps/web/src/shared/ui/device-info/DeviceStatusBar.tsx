import { For, Show, createUniqueId } from 'solid-js';
import { IconChevronRight, Skeleton, Tooltip } from '@carrot/ui';
import type { DeviceInfoRow } from './DeviceInfoDialog';

export function DeviceStatusBar(props: { title: string; rows: readonly DeviceInfoRow[]; onOpen: () => void }) {
  const id = createUniqueId();
  return (
    <div class="system-status-bar">
      <button type="button" class="system-status-bar__open" aria-labelledby={id + '-values ' + id + '-label'}
        aria-haspopup="dialog" onClick={() => props.onOpen()} />
      <span id={id + '-label'} hidden>{props.title}</span>
      <span id={id + '-values'} class="system-status-strip">
        <For each={props.rows} keyed={row => row.id}>
          {row => (
            <span class="system-status-cell">
              <span class="system-status-label">{row().label}</span>
              <span class="system-status-value">
                <Show when={row().note} fallback={row().value}>{note =>
                  <Tooltip label={row().label + ' ' + row().value} text={note()}>{row().value}</Tooltip>
                }</Show>
              </span>
            </span>
          )}
        </For>
      </span>
      <IconChevronRight class="cw-icon cw-icon--sm system-status-bar__chevron" aria-hidden="true" />
    </div>
  );
}

/** The same strip before its first reading, so that nothing below it moves. */
export function DeviceStatusSkeleton(props: { loading: string; labels: readonly string[] }) {
  return (
    <div class="system-status-bar system-status-bar--loading">
      <span class="cw-visually-hidden" role="status">{props.loading}</span>
      <span class="system-status-strip" aria-hidden="true">
        <For each={props.labels}>{label =>
          <span class="system-status-cell">
            <span class="system-status-label">{label}</span>
            <span class="system-status-value"><Skeleton /></span>
          </span>
        }</For>
      </span>
      <IconChevronRight class="cw-icon cw-icon--sm system-status-bar__chevron" aria-hidden="true" />
    </div>
  );
}
