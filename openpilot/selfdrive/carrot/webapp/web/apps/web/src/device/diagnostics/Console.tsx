import { Show, createEffect, createSignal } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type DiagnosticCommand } from '@carrot/protocol';
import { Button, SelectField } from '@carrot/ui';
import { labels } from './labels';
import { createAction, Feedback, type PanelProps } from './shared';

// The host runs these exact read-only commands. Nothing can be typed or added here.
const commands = {
  git_status: 'git status --short --branch', git_branch: 'git branch --verbose', git_log: 'git log --oneline',
  git_diff: 'git diff HEAD --stat', uptime: 'uptime', disk: 'df -h', memory: 'free',
} satisfies Record<DiagnosticCommand, string>;
const names = Object.keys(commands) as DiagnosticCommand[];

export function Console(props: PanelProps) {
  const t = () => labels[props.locale];
  const action = createAction();
  const [command, setCommand] = createSignal(names[0]);
  const [history, setHistory] = createSignal<string[]>([]);
  let output: HTMLPreElement | undefined;

  function run() {
    const id = command();
    if (action.busy() || !supportsFeature(props.features, 'run_diagnostic')) return;
    void action.run('running', signal => apiJson('post', '/api/v1/diagnostics/console', { signal, body: { command: id }, timeoutMs: 12_000 }), data => {
      // A clean working tree has no changes to list. That is an answer, not a failure.
      if (typeof data?.content !== 'string' || (!data.content.trim() && id !== 'git_diff')) throw new HttpError('invalid');
      const text = data.content.trim() ? data.content.trimEnd() : t().noChanges;
      setHistory(rows => [...rows.slice(-7), '$ ' + commands[id] + '\n' + text]);
      return undefined;
    });
  }
  createEffect(history, () => { if (output) output.scrollTop = output.scrollHeight; });

  return (
    <div class="diag-depth" role="group" aria-label={t().command}>
      <p class="cw-section-label">{t().command}</p>
      <p class="cw-supporting-text">{t().scope}</p>
      <SelectField label={t().command} value={command()} options={names.map(value => ({ value, label: commands[value] }))}
        onChange={value => {
          const id = names.find(item => item === value);
          if (id) setCommand(id);
        }} />
      <div class="diag-actions">
        <Button size="sm" variant="primary" onClick={run}>{t().run}</Button>
        <Button size="sm" variant="secondary" disabled={!history().length} onClick={() => setHistory([])}>{t().clear}</Button>
      </div>
      <Feedback action={action} locale={props.locale} />
      <Show when={history().length}>
        <pre ref={output} tabindex={0} role="log" aria-label={t().command}>{history().join('\n')}</pre>
      </Show>
    </div>
  );
}
