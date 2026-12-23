import { createSignal, Show } from 'solid-js';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../copy-field';
import { RECOVERY_PORT, recoveryAddress } from './recovery-address';
import { recoveryLabels } from './recovery-labels';
import './recovery.css';

export function RecoveryLink(props: { locale: Locale; compact?: boolean }) {
  const t = () => recoveryLabels[props.locale];
  return (
    <a class="cw-btn cw-btn--ghost cw-btn--sm terminal-recovery-link" data-autofocus={props.compact ? undefined : ''}
      href={recoveryAddress()} target="_blank" rel="external noopener noreferrer" referrerpolicy="no-referrer">
      {props.compact ? t().title : t().open}<span class="cw-visually-hidden"> ({t().newTab})</span>
    </a>
  );
}

export function RecoveryActions(props: { locale: Locale; inSupport?: boolean }) {
  const t = () => recoveryLabels[props.locale];
  const address = recoveryAddress();
  const [feedback, setFeedback] = createSignal<'copied' | 'manual'>();
  let input!: HTMLInputElement;

  return (
    <div class="terminal-recovery" role="group" aria-label={t().title}>
      <div class={props.inSupport ? 'support-share' : 'terminal-recovery-fields'}>
        <label class="cw-manual-field">
          {t().address} ({RECOVERY_PORT})
          <input class="terminal-recovery-address" ref={input} type="text" readonly autocomplete="off"
            value={address} spellcheck={false} onFocus={e => e.currentTarget.select()} />
        </label>
        <div class="terminal-recovery-actions">
          <Show when={!props.inSupport}><RecoveryLink locale={props.locale} /></Show>
          <Button size="sm" class="terminal-recovery-copy" aria-label={t().copy}
            onClick={() => setFeedback(copyField(input, address) ? 'copied' : 'manual')}>
            {props.inSupport ? t().shortCopy : t().copy}
          </Button>
        </div>
      </div>
      <span class="cw-supporting-text terminal-recovery-feedback" role="status">
        <Show when={feedback()}>{key => t()[key()]}</Show>
      </span>
    </div>
  );
}
