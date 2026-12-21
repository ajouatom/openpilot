import { IconBell, IconButton } from '@carrot/ui';
import { ShellCountBadge } from './Shell';

export function NotificationButton(props: { label: string; unread: number; onOpen: () => void }) {
  return (
    <IconButton class="app-notifications" aria-haspopup="dialog" size="sm"
      label={props.unread ? props.label + ' ' + props.unread : props.label} onClick={() => props.onOpen()}>
      <IconBell />
      <ShellCountBadge class="app-notifications__count" count={props.unread} />
    </IconButton>
  );
}
