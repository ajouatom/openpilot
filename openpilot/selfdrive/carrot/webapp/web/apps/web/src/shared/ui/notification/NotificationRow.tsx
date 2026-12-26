import { Show, createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconChevronDown, ProgressBar } from '@carrot/ui';
import './notification-center.css';

interface NotificationRowProps {
  id: string | number;
  noticeId?: string;
  status?: string;
  autofocus?: boolean;
  title: string;
  unread: boolean;
  unreadLabel: string;
  expanded: boolean;
  onToggle: () => void;
  body?: string;
  meta?: JSX.Element;
  /** Fraction of work completed, from 0 to 1. */
  progress?: number;
  progressLabel: string;
  children: JSX.Element;
}

export function NotificationRow(props: NotificationRowProps) {
  const detailId = createUniqueId();
  return (
    <li
      class="app-notification"
      data-job-id={props.id}
      data-notice={props.noticeId}
      data-status={props.status}
      data-read={props.unread ? 'false' : 'true'}
    >
      <button
        type="button"
        class="notification-center__toggle"
        data-autofocus={props.autofocus ? '' : undefined}
        aria-expanded={props.expanded ? 'true' : 'false'}
        aria-controls={detailId}
        onClick={props.onToggle}
      >
        <span class="app-notification__copy">
          <span class="notification-center__heading">
            <strong class="cw-section-label app-notification__title">{props.title}</strong>
            <Show when={props.unread}>
              <span class="app-notification__unread" role="img" aria-label={props.unreadLabel} />
            </Show>
          </span>
          <Show when={props.body}>
            <span class="cw-supporting-text app-notification__body">{props.body}</span>
          </Show>
          <Show when={props.meta}>
            {(meta) => <span class="notification-center__heading">{meta()}</span>}
          </Show>
        </span>
        <IconChevronDown class="cw-icon--sm" />
      </button>
      <Show when={Number.isFinite(props.progress)}>
        <ProgressBar value={props.progress! * 100} ariaLabel={props.progressLabel} />
      </Show>
      <div id={detailId} class="notification-result" hidden={!props.expanded}>
        <Show when={props.expanded}>{props.children}</Show>
      </div>
    </li>
  );
}
