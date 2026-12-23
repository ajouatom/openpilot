import { Show, createSignal, onCleanup, onSettled } from 'solid-js';
import { apiJson } from '@carrot/protocol';
import { Button, Dialog, SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { commandLabels } from './command-labels';
import { labels } from './labels';
import './commands.css';

const actions = ['help', 'web-intro', 'status', 'logs', 'start', 'stop'] as const;
type Action = typeof actions[number];

// Catalog entries enable known operations. Never interpret usage text as input.
function request(action: Action) {
  return action === 'help' || action === 'web-intro'
    ? { command: action, args: [] }
    : { command: 'vision', args: [action] };
}

export function Commands(props: { locale: Locale; onClose: () => void }) {
  const t = () => commandLabels[props.locale];
  const [available, setAvailable] = createSignal<Action[]>([]);
  const [selected, setSelected] = createSignal<Action>('help');
  const [state, setState] = createSignal<'loading' | 'loadError' | 'unavailable' | 'running' | 'failed' | 'empty' | undefined>('loading');
  const [output, setOutput] = createSignal('');
  const controller = new AbortController();
  const { signal } = controller;
  onCleanup(() => controller.abort());
  onSettled(() => { void load(); });

  async function load() {
    setState('loading');
    try {
      const data = await apiJson('get', '/api/v1/terminal/commands', { signal });
      if (signal.aborted) return;
      const names = new Set(data.commands.map(item => item.name));
      const allowed = actions.filter(action => names.has(request(action).command));
      if (data.ok !== true || data.command !== 'carrot') return setState('loadError');
      if (!allowed.length) return setState('unavailable');
      setAvailable(allowed);
      setSelected(allowed[0]);
      setState(undefined);
    } catch {
      if (!signal.aborted) setState('loadError');
    }
  }

  function select(value: string) {
    const action = available().find(item => item === value);
    if (!action || state() === 'running') return;
    setSelected(action);
    setOutput('');
    setState(undefined);
  }

  async function run() {
    const action = selected();
    if (state() === 'running' || !available().includes(action)) return;
    setState('running');
    setOutput('');
    try {
      const result = await apiJson('post', '/api/v1/terminal/commands/run', { signal, body: request(action) });
      if (signal.aborted) return;
      if (result.ok !== true || result.rc !== 0 || result.error !== '' || typeof result.out !== 'string') return setState('failed');
      if (action === 'web-intro') {
        if (result.out !== '/intro?preview=1') return setState('failed');
        window.location.assign(new URL(result.out, window.location.origin).href);
        return;
      }
      setOutput(result.out);
      setState(result.out ? undefined : 'empty');
    } catch {
      if (!signal.aborted) setState('failed');
    }
  }

  const usage = () => {
    const { command, args } = request(selected());
    return ['carrot', command, ...args].join(' ');
  };
  return (
    <Dialog open focusableBody title={t().title} closeLabel={labels[props.locale].close} onClose={props.onClose} class="terminal-commands">
      <div class="app-prefs-group">
        <Show when={available().length > 0}>
          <SelectField label={t().choose} value={selected()} disabled={state() === 'running'}
            options={available().map(value => ({ value, label: t()[value] }))} onChange={select} />
          <div class="app-prefs-group__actions">
            <code>{usage()}</code>
            <Button size="sm" variant="primary" disabled={state() === 'running'} onClick={() => void run()}>{t().run}</Button>
          </div>
        </Show>
        <div role="status">
          <Show when={state()}>{key => <p class="cw-supporting-text">{t()[key()]}</p>}</Show>
          <Show when={output()}><pre>{output()}</pre></Show>
        </div>
        <Show when={state() === 'unavailable' || state() === 'loadError'}>
          <Button size="sm" onClick={() => void load()}>{t().retry}</Button>
        </Show>
      </div>
    </Dialog>
  );
}
