import { For, Show, createSignal, onCleanup } from 'solid-js';
import { apiJson, HttpError, type ObdReply, type ObdRequest, type ObdStatus } from '@carrot/protocol';
import { Button, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../ConfirmDialog';
import { LegacyError, changeLegacy } from '../legacy';
import { decodeReply, didLabel, faultCodes, pidLabel, supportedPids } from './decoder';
import type { Labels, ReadView } from './labels';

type Result = ObdRequest & { reply: ObdReply; note?: string };
/** The installed server's answer. It saves the codes on the device before it clears them. */
type Cleared = { ok: boolean; response: string; raw?: string | null; backup: string };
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
  const [phase, setPhase] = createSignal<'reading' | 'clearing' | 'done' | 'timeout' | 'requestError'>();
  const [pending, setPending] = createSignal('');
  let current: AbortController | undefined;
  const [clearing, setClearing] = createSignal<Result>();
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
    clear();
  };
  onCleanup(() => current?.abort());

  // One button reads, cancels a running read and clears the finished one. After a failure it reads again.
  const run = async () => {
    if (reading() || phase() === 'done') return cancel();
    clear();
    const snapshot = props.status;
    if (!available() || !snapshot.connected || !snapshot.running || document.hidden) return;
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

  const name = (ecu: string) => props.status.ecus.find(item => item.ecu === ecu)?.name;
  const clearFaults = async () => {
    const row = clearing();
    setClearing(undefined);
    if (!row || phase() !== 'done') return;
    const { ecu, req } = row;
    current = new AbortController();
    const { signal } = current;
    setPhase('clearing');
    const update = (changes: Partial<Result>) => setRows(previous => previous.map(item => item.ecu === ecu ? { ...item, ...changes } : item));
    try {
      const { ok, response, raw, backup } = await changeLegacy<Cleared>('/api/obd/clear', { ecu }, signal);
      update({ note: props.t.response + ': ' + [ok ? props.t.cleared : response, raw].filter(Boolean).join(' ') + ' · ' + props.t.backup + ': ' + backup });
    } catch (error) {
      if (signal.aborted) return;
      const { kind, message } = error instanceof LegacyError ? error : { kind: 'failed', message: '' };
      // The server's reasons are Korean.
      update({ note: props.locale === 'ko' && message || (kind === 'refused' ? props.t.clearRefused : props.t.requestError) });
      return setPhase('done');
    }
    try {
      setPending(ecu + ' · ' + req);
      update({ reply: await apiJson('post', '/api/v1/obd/request', { signal, timeoutMs: 25000, body: { ecu, req } }) });
      setPhase('done');
    } catch {
      if (!signal.aborted) setPhase('requestError');
    }
  };

  const title = (row: Result) => {
    const id = row.req.slice(2);
    if (row.req.startsWith('01')) return '01 ' + id + (pidLabel(id, props.locale) === id ? '' : ' · ' + pidLabel(id, props.locale));
    return [row.ecu, name(row.ecu), row.req.startsWith('22') && didLabel(id, props.locale)].filter(Boolean).join(' · ');
  };
  return (
    <div class="bt-stack">
      <Show when={props.view === 'modules'}>
        <div class="bt-toggle obd-full">
          <span class="cw-section-label">{props.t.full}</span>
          <Switch checked={full()} label={props.t.full} disabled={reading()}
            onChange={value => { clear(); setFull(value); }} />
        </div>
      </Show>
      <Button size="sm" class="obd-read" disabled={(!available() && !phase()) || phase() === 'clearing'} onClick={run}>
        {reading() ? props.t.cancel : phase() === 'done' ? props.t.clear : props.t.read}
      </Button>
      <Show when={!available()}><p role="status">{props.t.none}</p></Show>
      <Show when={reading()}>
        <p data-obd="progress" role="status">{props.t.reading}</p>
      </Show>
      <Show when={props.view === 'faults'}><p class="cw-supporting-text">{props.t.clearHint}</p></Show>
      <Show when={phase() === 'requestError' || phase() === 'timeout'}>
        <p role="alert" data-obd="error">{phase() === 'timeout' ? props.t.timeout : props.t.requestError} ({pending()})</p>
      </Show>
      <Show when={phase() === 'done'}><p role="status" class="cw-visually-hidden">{props.t.done}</p></Show>
      <Show when={rows().length}>
        <dl class="obd-values" data-obd="results">
          <For each={rows()}>{row =>
            <div data-ecu={row.ecu} data-req={row.req}>
              <dt class="cw-supporting-text">{title(row)}</dt>
              <dd class="cw-section-label">{decodeReply(row.req, row.reply, props.locale, row.ecu)}</dd>
              <Show when={props.view === 'faults' && row.reply.ok && faultCodes(row.reply.hex).length}>
                <dd class="obd-clear-row"><Button size="sm" variant="danger" class="obd-clear" disabled={phase() !== 'done'} aria-haspopup="dialog"
                  aria-label={props.t.clearFaults + ' · ' + title(row)} onClick={() => setClearing(row)}>{props.t.clearFaults}</Button></dd>
              </Show>
              <Show when={row.note}>{note => <dd class="cw-supporting-text obd-note"><span role="status">{note()}</span></dd>}</Show>
            </div>
          }</For>
        </dl>
      </Show>
      <ConfirmDialog class="obd-confirm-clear" open={!!clearing()} title={props.t.clearFaults}
        body={clearing() ? [props.t.clearWarning, title(clearing()!), faultCodes(clearing()!.reply.hex).join('\n'), props.t.clearBackup].join('\n\n') : ''}
        confirmLabel={props.t.clearFaults} cancelLabel={props.t.cancel} closeLabel={props.t.cancel}
        onConfirm={() => void clearFaults()} onClose={() => setClearing(undefined)} />
    </div>
  );
}
