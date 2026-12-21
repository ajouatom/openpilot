import { Show } from 'solid-js';
import { IconChevronRight } from '@carrot/ui';
import { useListPosition } from '@/shared/navigation';

interface RowContent {
  title: string;
  detail?: string;
  status?: string;
}

function SystemRowContent(props: RowContent) {
  return <>
    <span class="system-row__copy">
      <strong class="system-row__title">{props.title}</strong>
      <Show when={props.detail}><span class="cw-supporting-text system-row__desc">{props.detail}</span></Show>
    </span>
    <Show when={props.status}><span class="system-row__side">{props.status}</span></Show>
    <IconChevronRight class="cw-icon cw-icon--sm system-row__chevron" aria-hidden="true" />
  </>;
}

export function SystemLinkRow(props: RowContent & { path: string }) {
  let link!: HTMLAnchorElement;
  useListPosition(props.path, () => link);
  return (
    <li>
      <a ref={link} data-list-key={props.path} class="system-row system-row--link" href={'#' + props.path}>
        <SystemRowContent {...props} />
      </a>
    </li>
  );
}

export function SystemActionRow(props: RowContent & { onClick: () => void; class?: string; disabled?: boolean }) {
  return (
    <li>
      <button type="button" class={'system-row system-row--button ' + (props.class ?? '')}
        aria-haspopup="dialog" disabled={props.disabled} onClick={() => props.onClick()}>
        <SystemRowContent {...props} />
      </button>
    </li>
  );
}

export function SystemDisclosureButton(props: RowContent & {
  panelId: string;
  expanded: boolean;
  register?: (button: HTMLButtonElement) => void;
  onToggle: () => void;
}) {
  return (
    <button
      type="button"
      ref={(button) => props.register?.(button)}
      class="system-row system-row--button"
      aria-expanded={props.expanded ? 'true' : 'false'}
      aria-controls={props.expanded ? props.panelId : undefined}
      onClick={() => props.onToggle()}
    >
      <SystemRowContent {...props} />
    </button>
  );
}
