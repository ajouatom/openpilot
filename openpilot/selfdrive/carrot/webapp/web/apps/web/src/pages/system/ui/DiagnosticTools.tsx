import { Show, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, SelectField } from '@carrot/ui';
import { t } from '@/shared/i18n';

// The two terminal examples share their output with the terminal and tmux views.
const [offset, setOffset] = createSignal(3);
const [history, setHistory] = createSignal<string[]>([]);

export function SampleConsole(props: { output: string }) {
  const lines = props.output.split('\n');
  const samples = [
    { name: 'git status --short --branch', output: lines[1] ?? '—' },
    { name: 'uptime', output: lines[3] ?? '—' },
    { name: 'df -h', output: '/data · 64 GB · 32 GB' },
    { name: 'free', output: 'RAM · 4096 MiB · 1360 MiB' },
  ];
  const [index, setIndex] = createSignal(0);
  const run = () => {
    const sample = samples[index()];
    setHistory((rows) => [...rows.slice(-7), '$ ' + sample.name + '\n' + sample.output]);
  };
  return (
    <div class="diag-depth">
      <p class="cw-section-label">{t('depthConsole')}</p>
      <p class="cw-supporting-text">{t('depthConsoleHelp')}</p>
      <SelectField value={String(index())} label={t('depthConsole')} onChange={(id) => setIndex(Number(id))}
        options={samples.map(({ name }, i) => ({ label: name, value: String(i) }))} />
      <div class="system-actions">
        <Button size="sm" variant="primary" onClick={run}>{t('depthRun')}</Button>
        <Button size="sm" variant="secondary" disabled={!history().length} onClick={() => setHistory([])}>{t('depthClear')}</Button>
      </div>
      <Show when={history().length}><pre role="log" aria-label={t('depthConsole')}>{history().join('\n')}</pre></Show>
    </div>
  );
}

export function SampleTransfer(props: { output: string; send: boolean }) {
  const [confirm, setConfirm] = createSignal(false);
  const [stage, setStage] = createSignal<'idle' | 'working' | 'cancelled' | 'done'>('idle');
  let timer: number | undefined;
  onCleanup(() => window.clearTimeout(timer));
  const working = () => stage() === 'working';
  const start = () => {
    setConfirm(false);
    setStage('working');
    timer = window.setTimeout(() => setStage('done'), 1100);
  };
  const cancel = () => {
    window.clearTimeout(timer);
    setStage('cancelled');
  };
  return (
    <div class="diag-depth">
      <p class="cw-section-label">{t('depthCaptured', { count: props.output.split('\n').length })}</p>
      <pre class="system-diagnostic-output"><code>{props.output}</code></pre>
      <div class="system-actions">
        <a download="carrot-tmux-sample.txt" class="cw-btn cw-btn--secondary cw-btn--sm"
          href={`data:text/plain;charset=utf-8,${encodeURIComponent(t('depthSample', { id: 'tmux' }) + '\n' + props.output)}`}>
          {t('depthDownload')}
        </a>
        <Button size="sm" variant={working() ? 'secondary' : 'primary'}
          aria-haspopup={props.send && !working() ? 'dialog' : undefined}
          onClick={() => working() ? cancel() : props.send ? setConfirm(true) : start()}>
          {t(working() ? 'cancel' : props.send ? 'depthSend' : 'depthCapture')}
        </Button>
      </div>
      <Show when={stage() !== 'idle'}>
        <p role="status">{stage() === 'working' ? t(props.send ? 'depthSending' : 'obdRunning') :
          stage() === 'cancelled' ? t('depthCancelled') : props.send ? t('depthSent') : t('depthCaptured', { count: props.output.split('\n').length })}</p>
      </Show>
      <Dialog open={confirm()} title={t('depthPreview')} closeLabel={t('close')} onClose={() => setConfirm(false)}
        footer={<>
          <Button size="sm" variant="secondary" onClick={() => setConfirm(false)}>{t('cancel')}</Button>
          <Button size="sm" variant="primary" onClick={start}>{t('depthSend')}</Button>
        </>}>
        <p>{t('depthSendCheck')}</p>
      </Dialog>
    </div>
  );
}

export function SampleClock() {
  return (
    <div class="diag-depth">
      <p role="status" class="cw-section-label">{t('depthOffset', { seconds: offset() })}</p>
      <Button size="sm" variant="secondary" disabled={!offset()} onClick={() => setOffset(0)}>{t('depthSync')}</Button>
    </div>
  );
}
