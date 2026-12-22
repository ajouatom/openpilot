import { Show, createEffect, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type DiagnosticCommand } from '@carrot/protocol';
import { Button, SelectField } from '@carrot/ui';
import { labels } from './labels';
import { createAction, Download, Feedback, textOf, type PanelProps } from './shared';

const commands: DiagnosticCommand[] = ['git_status', 'uptime', 'disk', 'memory'];

export function Console(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const [command, setCommand] = createSignal<DiagnosticCommand>(commands[0]);
  const [history, setHistory] = createSignal<{ id: DiagnosticCommand; text: string }[]>([]);
  let output: HTMLPreElement | undefined;

  function run() {
    const id = command();
    if (action.busy() || !supportsFeature(props.features, 'run_diagnostic')) return;
    void action.run('running', signal => apiJson('post', '/api/v1/diagnostics/console', { signal, body: { command: id } }), data => {
      const text = textOf(data);
      setHistory(rows => [...rows.slice(-7), { id, text }]);
      return undefined;
    });
  }
  createEffect(history, () => { if (output) output.scrollTop = output.scrollHeight; });

  return (
    <section class="app-prefs-group" aria-label={t().command} onKeyDown={e => {
      if (e.key === 'Escape' && !e.defaultPrevented && !e.isComposing && action.busy()) action.cancel();
    }}>
      <div class="app-prefs-group__actions diag-command-head">
        <h2 class="cw-section-title">{t().command}</h2>
        <Button size="sm" variant="ghost" class="diag-clear" disabled={!!action.busy() || !history().length}
          onClick={() => { setHistory([]); action.setResult('cleared'); }}>{t().clear}</Button>
      </div>
      <p class="cw-supporting-text">{t().scope}</p>
      <div class="app-prefs-group__actions">
        <SelectField label={t().command} value={command()} disabled={!!action.busy()}
          options={commands.map(value => ({ value, label: t()[value] }))}
          onChange={value => {
            const id = commands.find(item => item === value);
            if (id) setCommand(id);
          }} />
        <Button size="sm" class="diag-run" variant="primary" disabled={!!action.busy()} onClick={run}>{t().run}</Button>
        <Show when={action.busy()}>
          <Button size="sm" class="diag-cancel" onClick={action.cancel}>{t().cancel}</Button>
        </Show>
      </div>
      <Feedback action={action} locale={props.locale} />
      <Show when={history().length}>
        <pre ref={output} tabindex={0} role="log" aria-label={t().history}>
          {history().map(row => t()[row.id] + '\n' + row.text).join('\n\n')}
        </pre>
      </Show>
    </section>
  );
}

export function Report(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const [preview, setPreview] = createSignal<string>();
  let section: HTMLElement | undefined;
  function cancel() {
    action.cancel();
    setPreview(undefined);
    requestAnimationFrame(() => section?.querySelector<HTMLButtonElement>('.diag-report')?.focus());
  }
  function prepare() {
    if (action.busy() || preview() || !supportsFeature(props.features, 'diagnostic_report')) return;
    void action.run('preparing', signal => apiJson('get', '/api/v1/diagnostics/report', { signal }), data => {
      setPreview(textOf(data));
      requestAnimationFrame(() => {
        section?.scrollIntoView({ block: 'nearest' });
        section?.querySelector<HTMLElement>('.diag-report-preview')?.focus();
      });
      return 'ready';
    });
  }
  return (
    <section ref={section} class="app-prefs-group" aria-label={t().report} onKeyDown={e => {
      if (e.key === 'Escape' && !e.defaultPrevented && !e.isComposing && (preview() || action.busy())) cancel();
    }}>
      <h2 class="cw-section-title">{t().report}</h2>
      <p class="cw-supporting-text">{t().reportScope}</p>
      <Show when={preview()}>{text =>
        <pre class="diag-report-preview" tabindex={0} role="region" aria-label={t().preview}>{text()}</pre>
      }</Show>
      <div class="app-prefs-group__actions">
        <Show when={preview()} fallback={
          <Button size="sm" class="diag-report" disabled={!!action.busy()} onClick={prepare}>{t().preview}</Button>
        }>{text => <Download text={text()} filename="carrot-diagnostics.txt" locale={props.locale} disabled={false} />}</Show>
        <Show when={action.busy() || preview()}>
          <Button size="sm" class="diag-cancel" variant="ghost" onClick={cancel}>{preview() ? t().close : t().cancel}</Button>
        </Show>
      </div>
      <Feedback action={action} locale={props.locale} />
    </section>
  );
}
