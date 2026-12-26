import { SystemRowContent, type SystemRowProps } from '@/shared/ui/system-row';
import { useListPosition } from '@/shared/navigation';

export { SystemActionRow } from '@/shared/ui/system-row';

export function SystemLinkRow(props: SystemRowProps & { path: string }) {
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

export function SystemDisclosureButton(props: SystemRowProps & {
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
