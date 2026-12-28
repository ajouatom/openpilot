import { Show } from 'solid-js';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ownerLabels } from './owner-labels';
import { requested, type Owner } from './owner-socket';
import { TypingPill } from './typing-pill';
import './guest-activity.css';

/** What a support guest writes and asks for, between the output and the key row. */
export function GuestActivity(props: { owner: Owner; locale: Locale }) {
  const { owner } = props;
  const t = () => ownerLabels[props.locale];
  const request = () => owner.active()?.pending[0];
  function decide(approve: boolean) {
    const session = owner.active();
    const item = request();
    if (session && item) owner.send({ type: 'decide', session_id: session.session_id, request_id: item.request_id, approve });
  }
  return (
    <div class="support-guest">
      <TypingPill who={t().guest} text={owner.typing()} />
      <Show when={request()}>{item =>
        <div class="support-guest__request" role="group" aria-label={t().approval} data-request-id={item().request_id}>
          <code title={requested(item())}>{requested(item())}</code>
          <div class="support-guest__actions">
            <Button variant="primary" size="sm" disabled={owner.busy()} onClick={() => decide(true)}>{t().run}</Button>
            <Button variant="secondary" size="sm" disabled={owner.busy()} onClick={() => decide(false)}>{t().reject}</Button>
          </div>
        </div>
      }</Show>
    </div>
  );
}
