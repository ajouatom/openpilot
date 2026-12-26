import { createEffect } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import { createReboot } from '../power';
import { labels as powerLabels } from '../power/labels';
import { labels } from './labels';

/** Changed files run after a restart. The driver decides when, and a refusal stays here with its reason. */
export function RebootDialog(props: {
  locale: Locale; features: Capabilities | undefined; notify: (text: string) => void; onClose: () => void;
}) {
  const t = () => labels[props.locale];
  const message = () => powerLabels[props.locale].actions.reboot[2];
  const reboot = createReboot(props);
  reboot.ask();
  createEffect(() => reboot.state() === 'requested', requested => {
    if (!requested) return;
    props.notify(message());
    props.onClose();
  });
  function confirm() {
    reboot.confirm();
    // The pressed button is disabled from here on.
    requestAnimationFrame(() => document.querySelector<HTMLElement>('.device-update__reboot-confirm .device-confirm__cancel')?.focus());
  }
  return (
    <ConfirmDialog class="device-update__reboot-confirm" variant="primary" title={t().rebootNow} body={message()}
      confirmLabel={t().rebootNow} cancelLabel={reboot.settled() ? t().close : t().cancel} closeLabel={t().close}
      disabled={!reboot.ready()} onConfirm={confirm} onClose={props.onClose}>
      <reboot.Status />
    </ConfirmDialog>
  );
}
