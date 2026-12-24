import { Show } from 'solid-js';
import { IconChevronRight, Skeleton } from '@carrot/ui';

export interface SystemRowProps {
  title: string;
  detail?: string;
  /** The current value, at the end of the row. */
  status?: string;
  /** The value is on its way. */
  loading?: boolean;
}

export function SystemRowContent(props: SystemRowProps & { static?: boolean }) {
  return <>
    <span class="system-row__copy">
      <strong class="system-row__title">{props.title}</strong>
      <Show when={props.detail}><span class="cw-supporting-text system-row__desc">{props.detail}</span></Show>
    </span>
    <Show when={props.status} fallback={
      <Show when={props.loading}><Skeleton class="system-row__loading" /></Show>
    }><span class="system-row__side">{props.status}</span></Show>
    <Show when={!props.static}>
      <IconChevronRight class="cw-icon cw-icon--sm system-row__chevron" aria-hidden="true" />
    </Show>
  </>;
}

/** Opens a dialog. Without a handler the row only shows its value. */
export function SystemActionRow(props: SystemRowProps & { onClick?: () => void; class?: string; disabled?: boolean }) {
  return (
    <li>
      <Show when={props.onClick} fallback={
        <div class={'system-row ' + (props.class ?? '')}><SystemRowContent {...props} static /></div>
      }>
        <button type="button" class={'system-row system-row--button ' + (props.class ?? '')}
          aria-haspopup="dialog" disabled={props.disabled} onClick={() => props.onClick?.()}>
          <SystemRowContent {...props} />
        </button>
      </Show>
    </li>
  );
}
