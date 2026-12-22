import { createSignal, onCleanup } from 'solid-js';
import type { ApplyResult, BackupPreview } from '@carrot/protocol';
import { compare, previewFailure, previousPayload, restore, restoreFailure, type Preview } from './source';

type Review = Preview & { retry?: boolean; preselect?: boolean };
type Receipt = { result: ApplyResult; changes: BackupPreview['changes'] };

export function createReview(writable: boolean) {
  const [text, setText] = createSignal('');
  const [filename, setFilename] = createSignal('');
  const [previous, setPrevious] = createSignal(false);
  const [noPrevious, setNoPrevious] = createSignal(false);
  const [busy, setBusy] = createSignal<'comparing' | 'restoring'>();
  const [error, setError] = createSignal<ReturnType<typeof previewFailure>>();
  const [warning, setWarning] = createSignal<ReturnType<typeof restoreFailure>>();
  const [receipt, setReceipt] = createSignal<Receipt>();
  const [preview, setPreview] = createSignal<Review>();
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  function clear() {
    request?.abort();
    setBusy(undefined);
    setFilename('');
    setPrevious(false);
    setNoPrevious(false);
    setError(undefined);
    setWarning(undefined);
    setReceipt(undefined);
    setPreview(undefined);
  }

  function edit(value: string) {
    if (busy() === 'restoring') return;
    clear();
    setText(value);
  }

  async function inspect(source?: File | 'previous') {
    if (busy() === 'restoring') return;
    clear();
    if (source) {
      setText('');
      if (source === 'previous') setPrevious(true);
      else setFilename(source.name);
    }
    request = new AbortController();
    const { signal } = request;
    setBusy('comparing');
    try {
      const input = source === 'previous' ? await previousPayload(signal) : source ?? text();
      signal.throwIfAborted();
      if (input === undefined) return setNoPrevious(true);
      const snapshot = await compare(input, signal);
      if (!signal.aborted) setPreview(snapshot);
    } catch (reason) {
      if (!signal.aborted) setError(previewFailure(reason));
    } finally {
      if (!signal.aborted) setBusy(undefined);
    }
  }

  async function submit(keys: string[]) {
    const before = preview();
    if (busy() || !writable || !before?.data.revision || !keys.length) return;
    const { payload, data } = before;
    const expected_revision = before.data.revision;
    request = new AbortController();
    const { signal } = request;
    setBusy('restoring');
    setPreview(undefined);
    setReceipt(undefined);
    setWarning(undefined);
    try {
      let outcome: ApplyResult | undefined;
      try {
        outcome = await restore({ payload, keys, expected_revision }, signal);
        if (signal.aborted) return;
        setReceipt({ result: outcome, changes: data.changes });
        if (outcome.incomplete) setWarning('unknown');
        else if (!outcome.failed.length) return;
      } catch (reason) {
        if (signal.aborted) return;
        setWarning(restoreFailure(reason));
      }

      // Never replay a write. Recompare the original bytes and discard the stale selection.
      setBusy('comparing');
      const next = await compare(payload, signal);
      if (signal.aborted) return;
      const retry = outcome?.failed.length ? outcome.failed : before.retry && !outcome ? keys : undefined;
      const considered = new Set(retry ?? keys);
      const changes = next.data.changes.filter(row => considered.has(row.key));
      setPreview({ payload, data: { ...next.data, changes }, retry: !!retry,
        preselect: !!outcome && !outcome.incomplete });
    } catch (reason) {
      if (!signal.aborted) setError(previewFailure(reason));
    } finally {
      if (!signal.aborted) setBusy(undefined);
    }
  }

  return { text, filename, previous, noPrevious, busy, error, warning, receipt, preview, edit, inspect, submit };
}
