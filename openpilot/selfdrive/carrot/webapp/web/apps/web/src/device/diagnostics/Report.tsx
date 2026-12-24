import { createSignal, Show } from 'solid-js';
import { apiJson, supportsFeature } from '@carrot/protocol';
import { Button } from '@carrot/ui';
import { downloadText } from '../download';
import { labels } from './labels';
import './overview.css';
import { createAction, Feedback, textOf, type PanelProps } from './shared';

export function Report(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const [manual, setManual] = createSignal<string>();
  function save() {
    if (action.busy() || !supportsFeature(props.features, 'diagnostic_report')) return;
    setManual(undefined);
    void action.run('preparing', signal => apiJson('get', '/api/v1/diagnostics/report', { signal }), data => {
      const text = textOf(data);
      try {
        downloadText('carrot-diagnostics.txt', text, 'text/plain');
      } catch {
        // The text can still be copied if the browser blocks the file.
        setManual(text);
      }
      return undefined;
    });
  }
  return (
    <div class="diag-report" role="group" aria-label={t().report}>
      <p class="cw-supporting-text">{t().reportScope}</p>
      <Button variant="secondary" size="sm" onClick={save}>{t().saveReport}</Button>
      <Feedback action={action} locale={props.locale} />
      <Show when={manual()}>{text =>
        <label class="cw-manual-field">
          <span role="alert">{t().downloadFailed}</span>
          <textarea readonly rows={6} aria-label={t().report} value={text()} onFocus={event => event.currentTarget.select()} />
        </label>
      }</Show>
    </div>
  );
}
