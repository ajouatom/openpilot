import { Show } from 'solid-js';
import { IconBell, IconButton } from '@carrot/ui';
import { ShellCountBadge } from './Shell';

export function NotificationButton(props: {
  label: string; unread: number;
  /** Short news shown beside the bell until it is read. */
  tip?: string;
  onOpen: () => void;
}) {
  return (
    <>
      <Show when={props.tip}>
        <button type="button" class="app-tip" aria-haspopup="dialog" onClick={() => props.onOpen()}>
          <span class="app-tip__text">{props.tip}</span>
        </button>
      </Show>
      <IconButton class="app-notifications" aria-haspopup="dialog" size="sm"
        label={props.unread ? props.label + ' ' + props.unread : props.label} onClick={() => props.onOpen()}>
        <IconBell />
        <ShellCountBadge class="app-notifications__count" count={props.unread} />
      </IconButton>
    </>
  );
}
