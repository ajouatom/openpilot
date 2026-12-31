import { Show, createEffect, createSignal, createUniqueId } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type PowerAction, type RecoveryPush, type TmuxPreview } from '@carrot/protocol';
import { ActionMenu, Button, Dialog, type ActionMenuItem } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { downloadText } from '../download';
import { labels as powerLabels } from '../power/labels';
import { createPowerSource } from '../power/source';
import { recoveryCopy as copy, type Question } from './copy';
import { labels } from './labels';
import { labels as models } from '../models/labels';
import { RecoveryModels } from './RecoveryModels';

export function RecoveryTools(props: { locale: Locale; features: Capabilities | undefined; notice: (message: string) => void }) {
  const [push, setPush] = createSignal<RecoveryPush>();
  const [choosing, setChoosing] = createSignal(false);
  const [working, setWorking] = createSignal(false);
  const [question, setQuestion] = createSignal<Question>();
  const power = createPowerSource(() => props.features);
  const message = createUniqueId();
  const supports = (feature: Parameters<typeof supportsFeature>[1]) => supportsFeature(props.features, feature);

  createEffect(() => supports('recovery_push'), available => {
    if (!available) return;
    const controller = new AbortController();
    apiJson('get', '/api/v1/recovery/push', { signal: controller.signal, timeoutMs: 15_000 }).then(setPush, () => {
      if (!controller.signal.aborted) setPush({ enabled: false, state: 'unavailable' });
    });
    return () => controller.abort();
  });

  /** One request at a time. Its end is always told, also when it fails. */
  async function run(name: string, task: () => Promise<string>) {
    if (working()) return;
    setWorking(true);
    try { props.notice(await task()); }
    catch { props.notice(name + ' ' + copy.failed); }
    finally { setWorking(false); }
  }
  const switchPush = () => run(copy.tool.push, async () => {
    const saved = await apiJson('patch', '/api/v1/recovery/push', { body: { enabled: !push()?.enabled }, timeoutMs: 15_000 });
    setPush(saved);
    return copy.pushed(saved.enabled);
  });
  const capture = (): Promise<TmuxPreview> => apiJson('post', '/api/v1/diagnostics/tmux', {});
  const download = () => run(copy.tool.download, async () => {
    downloadText('carrot-tmux.txt', (await capture()).content, 'text/plain');
    return copy.captured;
  });
  const send = () => run(copy.tool.send, async () => {
    const { ticket, target } = await capture();
    if (!target) throw new Error('No destination');
    // An interrupted upload might have arrived. A second try starts from a new capture.
    const receipt = await apiJson('post', '/api/v1/diagnostics/tmux/send', { body: { ticket }, timeoutMs: 50_000 });
    if (receipt.sent !== true) throw new Error('Not sent');
    return copy.sent;
  });

  function ask(action: PowerAction, first: Question) {
    setQuestion(first);
    void power.ask(action);
  }
  function cancel() {
    setQuestion(undefined);
    power.cancel();
  }
  function confirm() {
    if (question() === copy.reboot) return setQuestion(copy.rebootAgain);
    setQuestion(undefined);
    power.confirm();
  }
  createEffect(power.outcome, outcome => {
    if (outcome && outcome.state !== 'pending') {
      props.notice(outcome.state === 'requested' ? copy.restarting : powerLabels[props.locale][outcome.state]);
    }
  });

  // Getters keep the open menu's rows in place while the switch changes.
  const items: ActionMenuItem[] = [
    {
      label: copy.tool.push, keepOpen: true,
      get disabled() { return working() || push()?.state !== 'ready'; },
      get detail() { const state = push()?.state; return state && copy.push[state]; },
      get checked() { return push()?.enabled ?? false; },
      onSelect: () => void switchPush(),
    },
    { label: copy.tool.download, get disabled() { return working() || !supports('capture_tmux'); }, onSelect: () => void download() },
    { label: copy.tool.send, get disabled() { return working() || !supports('send_tmux'); }, onSelect: () => void send() },
    {
      get label() { return models[props.locale].internal; },
      get disabled() { return working() || !supports('get_models') || !supports('select_model'); },
      onSelect: () => setChoosing(true),
    },
    { label: copy.tool.rebuild, tone: 'danger', get disabled() { return !power.supported(); }, onSelect: () => ask('rebuild_all', copy.rebuild) },
    { label: copy.tool.reboot, tone: 'danger', get disabled() { return !power.supported(); }, onSelect: () => ask('reboot', copy.reboot) },
  ];

  return <>
    <ActionMenu triggerClass="system-terminal__reconnect" triggerText={copy.tools} label={copy.tools}
      menuLabel={copy.tools} items={items} />
    <Show when={choosing()}>
      <RecoveryModels locale={props.locale} features={props.features} close={() => setChoosing(false)} />
    </Show>
    <Show keyed when={question()}>{([title, text, verb]) =>
      <Dialog open class="recovery-dialog" title={title} describedBy={message} closeLabel={labels[props.locale].close}
        onClose={cancel} footer={<>
          <Button variant="secondary" size="sm" onClick={cancel}>{labels[props.locale].cancel}</Button>
          <Button variant="primary" size="sm" disabled={!power.preview()?.count} onClick={confirm}>{verb}</Button>
        </>}>
        <p id={message} class="recovery-message">{text}</p>
        <Show when={power.error()}>{key => <p role="alert">{powerLabels[props.locale][key()]}</p>}</Show>
      </Dialog>
    }</Show>
  </>;
}
