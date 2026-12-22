import { For, Show, createSignal, onCleanup } from 'solid-js';
import { apiJson, HttpError, type ObdReply, type ObdRequest, type ObdStatus } from '@carrot/protocol';
import { Button, Spinner, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { decodeReply, didLabel, pidLabel, supportedPids } from './decoder';
import type { Labels, ReadView } from './labels';

type Result = ObdRequest & { reply: ObdReply };
type Read = (ecu: string, req: string) => Promise<ObdReply>;

async function standard(ecu: string, read: Read) {
  // Each support bitmap advertises both data PIDs and the next bitmap, if present.
  const supported = new Set<string>();
  for (let base = 0; base < 256; base += 32) {
    const code = base.toString(16).toUpperCase().padStart(2, '0');
    if (base && !supported.has(code)) break;
    const reply = await read(ecu, '01' + code);
    if (!reply.ok) break;
    for (const pid of supportedPids('01' + code, reply.hex)) {
      if (/^[0-9A-F]{2}$/.test(pid)) supported.add(pid);
    }
  }
  for (const pid of [...supported].sort()) {
    if (parseInt(pid, 16) % 32) await read(ecu, '01' + pid);
  }
}

function ids(status: ObdStatus, full: boolean) {
  const allowed = new Set(status.ident.filter(id => /^[0-9A-F]{4}$/.test(id)));
  return full ? [...allowed] : status.quick_ident.filter(id => allowed.has(id));
}

export function ReadPanel(props: { view: ReadView; status: ObdStatus; locale: Locale; t: Labels }) {
  const [full, setFull] = createSignal(false);
  const [rows, setRows] = createSignal<Result[]>([]);
  const [phase, setPhase] = createSignal<'reading' | 'done' | 'cancelled' | 'timeout' | 'requestError'>();
  const [pending, setPending] = createSignal('');
  let current: AbortController | undefined;
  const reading = () => phase() === 'reading';
  const available = () => props.view === 'standard' ? /^[0-9A-F]{3}$/.test(props.status.mode01)
    : props.status.ecus.length && (props.view === 'faults' || ids(props.status, full()).length);
  const clear = () => {
    setRows([]);
    setPhase(undefined);
  };
  const cancel = () => {
    current?.abort();
    current = undefined;
    setPhase('cancelled');
  };
  onCleanup(() => current?.abort());

  const run = async () => {
    if (current) return cancel();
    const snapshot = props.status;
    if (!available() || !snapshot.connected || !snapshot.running || document.hidden) return;
    clear();
    current = new AbortController();
    const { signal } = current;
    setPhase('reading');
    const read: Read = async (ecu, req) => {
      signal.throwIfAborted();
      setPending(ecu + ' · ' + req);
      const reply = await apiJson('post', '/api/v1/obd/request', { signal, timeoutMs: 25000, body: { ecu, req } });
      signal.throwIfAborted();
      if (typeof reply?.ok !== 'boolean' || typeof reply.hex !== 'string' || typeof reply.error !== 'string') {
        throw new HttpError('invalid');
      }
      setRows(previous => [...previous, { ecu, req, reply }]);
      if (reply.error === 'disconnected') throw new HttpError('invalid');
      return reply;
    };
    try {
      if (props.view === 'standard') {
        await standard(snapshot.mode01, read);
      } else {
        const commands = props.view === 'faults' ? ['1902FF'] : ids(snapshot, full()).map(id => '22' + id);
        for (const device of snapshot.ecus) {
          for (const req of commands) await read(device.ecu, req);
        }
      }
      if (!signal.aborted) setPhase('done');
    } catch (error) {
      if (!signal.aborted) setPhase(error instanceof HttpError && (error.kind === 'timeout' || error.status === 504)
        ? 'timeout' : 'requestError');
    } finally {
      if (!signal.aborted) current = undefined;
    }
  };

  const title = (row: Result) => {
    const id = row.req.slice(2);
    const text = row.req.startsWith('01') ? pidLabel(id, props.locale)
      : row.req.startsWith('22') ? didLabel(id, props.locale)
      : props.status.ecus.find(item => item.ecu === row.ecu)?.name;
    return [row.ecu, row.req, text !== id && text].filter(Boolean).join(' · ');
  };
  const action = () => props.view === 'standard' ? props.t.readPids : props.t.readAll;
  return (
    <div class="bt-stack">
      <Show when={props.view === 'modules'}>
        <div class="bt-toggle obd-full">
          <span class="cw-section-label">{props.t.full}</span>
          <Switch checked={full()} label={props.t.full} disabled={reading()}
            onChange={value => { clear(); setFull(value); }} />
        </div>
      </Show>
      <Show when={props.view === 'faults'}><p class="cw-supporting-text">{props.t.faultHint}</p></Show>
      <div class="bt-actions">
        <Button size="sm" class="obd-read" variant={reading() ? 'secondary' : 'primary'}
          disabled={!available() && !reading()} onClick={run}>{reading() ? props.t.cancel : action()}</Button>
        <Show when={phase() && !reading()}>
          <Button size="sm" class="obd-clear" onClick={clear}>{props.t.clear}</Button>
        </Show>
      </div>
      <Show when={!available()}><p role="status">{props.t.none}</p></Show>
      <Show when={reading()}>
        <div class="bt-actions" data-obd="progress" role="status">
          <Spinner size="sm" />{props.t.reading} ({rows().length}) <span>{pending()}</span>
        </div>
      </Show>
      <Show when={phase() === 'requestError' || phase() === 'timeout'}>
        <p role="alert" data-obd="error">{phase() === 'timeout' ? props.t.timeout : props.t.requestError} ({pending()})</p>
      </Show>
      <Show when={phase() === 'done' || phase() === 'cancelled'}>
        <p role="status" class="cw-supporting-text">{phase() === 'done' ? props.t.done : props.t.cancelled} ({rows().length})</p>
      </Show>
      <Show when={rows().length}>
        <dl class="obd-values" data-obd="results">
          <For each={rows()}>{row =>
            <div data-ecu={row.ecu} data-req={row.req}>
              <dt class="cw-supporting-text">{title(row)}</dt>
              <dd class="cw-section-label">{decodeReply(row.req, row.reply, props.locale, row.ecu)}</dd>
            </div>
          }</For>
        </dl>
      </Show>
    </div>
  );
}
