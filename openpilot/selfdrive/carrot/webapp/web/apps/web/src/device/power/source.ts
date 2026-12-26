import { createSignal, onCleanup } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type PowerAction, type PowerPreview, type PowerReceipt,
} from '@carrot/protocol';

type Failure = 'conflict' | 'unavailable' | 'invalid' | 'failed' | 'unknown';
type Outcome = {
  action: PowerAction;
  state: Failure | 'pending' | 'complete' | 'requested' | 'incomplete';
  receipt?: PowerReceipt;
};

const count = (n: number) => Number.isSafeInteger(n) && n >= 0;
export const countsItems = (action: PowerAction) =>
  action === 'reset_settings' || action === 'delete_logs' || action === 'delete_videos';

function failure(error: unknown, submitted: boolean): Failure {
  if (error instanceof HttpError) {
    if (error.status === 409) return 'conflict';
    if (error.status === 503) return 'unavailable';
    if (error.status === 400) return 'invalid';
  }
  return submitted ? 'unknown' : 'failed';
}

async function submit({ action, ticket, count: expected, skipped }: PowerPreview): Promise<Outcome> {
  try {
    const receipt = await apiJson('post', '/api/v1/system/power/apply', { body: { action, ticket } });
    if (receipt?.action !== action || receipt.count !== expected || receipt.skipped !== skipped
      || !count(receipt.applied) || receipt.applied > expected || typeof receipt.requested !== 'boolean'
      || (countsItems(action) && receipt.requested))
      return { action, state: 'unknown' };
    const incomplete = receipt.applied < expected || receipt.skipped > 0 || (!countsItems(action) && !receipt.requested);
    return { action, receipt, state: incomplete ? 'incomplete' : receipt.requested ? 'requested' : 'complete' };
  } catch (error) {
    return { action, state: failure(error, true) };
  }
}

// Both screens must wait for an outstanding write even if the user navigates away.
let pending: { action: PowerAction; result: Promise<Outcome> } | undefined;

export function createPowerSource(features: () => Capabilities | undefined) {
  const supported = () => supportsFeature(features(), 'preview_power') && supportsFeature(features(), 'apply_power');
  const [action, setAction] = createSignal<PowerAction>();
  const [preview, setPreview] = createSignal<PowerPreview>();
  const [error, setError] = createSignal<Failure>();
  const [outcome, setOutcome] = createSignal<Outcome>();
  let read: AbortController | undefined;
  let disposed = false;
  onCleanup(() => {
    disposed = true;
    read?.abort();
  });

  function observe(write: NonNullable<typeof pending>) {
    setOutcome({ action: write.action, state: 'pending' });
    void write.result.then(result => {
      if (!disposed) setOutcome(result);
    });
  }
  if (pending) observe(pending);

  function cancel() {
    read?.abort();
    read = undefined;
    setAction(undefined);
    setPreview(undefined);
    setError(undefined);
  }

  async function ask(action: PowerAction) {
    if (!supported() || read || pending) return;
    const request = read = new AbortController();
    setAction(action);
    setOutcome(undefined);
    try {
      const data = await apiJson('post', '/api/v1/system/power/preview', { body: { action }, signal: request.signal });
      if (request.signal.aborted) return;
      if (data?.action !== action || !count(data.count) || !count(data.skipped)
        || typeof data.ticket !== 'string' || !data.ticket.trim()) return setError('failed');
      setPreview(data);
    } catch (error) {
      if (!request.signal.aborted) setError(failure(error, false));
    }
  }

  function confirm() {
    const plan = preview();
    if (!supported() || !read || read.signal.aborted || pending || !plan?.count || plan.action !== action()) return;
    cancel();
    pending = { action: plan.action, result: submit(plan).finally(() => { pending = undefined; }) };
    observe(pending);
  }

  return { supported, action, preview, error, outcome, ask, cancel, confirm };
}
