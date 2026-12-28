import { SystemRowContent, type SystemRowProps } from '@/shared/ui/system-row';

interface Props extends SystemRowProps {
  disabled?: boolean;
  onClick: () => void;
  /** Set when the row reveals this panel below it. Otherwise it opens a dialog. */
  panel?: string;
  expanded?: boolean;
}

export function SystemRow(props: Props) {
  const expanded = () => props.panel ? props.expanded ? 'true' : 'false' : undefined;
  return (
    <button type="button" class="system-row system-row--button" disabled={props.disabled}
      aria-haspopup={props.panel ? undefined : 'dialog'} aria-expanded={expanded()}
      aria-controls={props.expanded ? props.panel : undefined} onClick={() => props.onClick()}>
      <SystemRowContent title={props.title} detail={props.detail} status={props.status} />
    </button>
  );
}
