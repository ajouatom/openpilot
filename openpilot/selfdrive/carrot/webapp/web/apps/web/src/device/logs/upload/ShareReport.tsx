import { createSignal } from 'solid-js';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../../copy-field';
import { uploadLabels } from './labels';

/** The result as people paste it into Discord when they ask for help. The button comes first, or a phone hides it below the text. */
export function ShareReport(props: { text: string; locale: Locale; open: boolean }) {
  const t = () => uploadLabels[props.locale];
  const [copied, setCopied] = createSignal<boolean>();
  let field!: HTMLTextAreaElement;
  return (
    <details class="log-job__share" open={props.open}>
      <summary>{t().share}</summary>
      <div class="cw-manual-field">
        <div class="log-job__line">
          <span role="status" class="cw-supporting-text">
            {copied() === undefined ? t().shareHint : copied() ? t().copied : t().copyManually}
          </span>
          <Button size="sm" variant="primary" class="log-job__copy"
            onClick={() => setCopied(copyField(field, props.text))}>{t().copy}</Button>
        </div>
        <textarea ref={field} readonly rows={7} spellcheck={false} aria-label={t().share} value={props.text} />
      </div>
    </details>
  );
}
