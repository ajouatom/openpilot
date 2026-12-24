import { createEffect, Show } from 'solid-js';
import { Button, ProgressBar } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { joined } from './describe';
import { labels } from './labels';

/** One running or failed task, shown where it was started. The server reports no percentage. */
export function JobStatus(props: {
  title: string; locale: Locale; error?: string; cancel?: () => void; retry?: () => void;
}) {
  const t = () => labels[props.locale];
  let status: HTMLParagraphElement | undefined;
  // A disabled action or a removed button can leave focus on the document.
  createEffect(() => props.error, () => {
    const frame = requestAnimationFrame(() => {
      const active = document.activeElement;
      if (status?.isConnected && (active === document.body || active === status.closest('dialog'))) status.focus();
    });
    return () => cancelAnimationFrame(frame);
  });
  return (
    <div class="maintenance-stack device-update__job" data-status={props.error ? 'failed' : 'running'}>
      <p ref={status} role="status" tabindex="-1" class="cw-supporting-text">{joined(props.title, props.error ?? t().running)}</p>
      <Show when={!props.error}><ProgressBar ariaLabel={props.title} /></Show>
      <Show when={!props.error && props.cancel}>
        <Button size="sm" onClick={() => props.cancel?.()}>{t().stop}</Button>
      </Show>
      <Show when={props.error && props.retry}>
        <Button size="sm" class="device-update__job-retry" onClick={() => props.retry?.()}>{t().retry}</Button>
      </Show>
    </div>
  );
}
