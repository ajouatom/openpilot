import { Button } from '@carrot/ui';
import { Show } from 'solid-js';
import { t } from '@/shared/i18n';

interface SummaryRowProps {
  label: string;
  value: string;
  onChange?: () => void;
}

/** Label/value row for the review step and the landing placeholder. */
export function SummaryRow(props: SummaryRowProps) {
  return (
    <div class="intro-summary__row">
      <dt class="intro-summary__label">{props.label}</dt>
      <dd class="intro-summary__value">
        <span class="intro-summary__text">{props.value}</span>
        <Show when={props.onChange}>
          <Button
            variant="ghost"
            class="intro-link"
            aria-label={t('review.changeItem', { label: props.label })}
            onClick={props.onChange}
          >
            {t('common.change')}
          </Button>
        </Show>
      </dd>
    </div>
  );
}
