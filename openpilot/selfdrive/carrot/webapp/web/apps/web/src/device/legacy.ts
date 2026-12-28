/** Features that the installed Rust server answers. Its addresses are listed in crates/server/src/http/legacy.rs. */

/** `refused`: the car's state does not allow it now. `off`: nothing answers, and the device starts it again by itself. */
type Problem = 'refused' | 'off' | 'failed';

export class LegacyError extends Error {
  readonly kind: Problem;
  /** The whole answer, when the server sent an object. */
  readonly answer: unknown;

  /** The message is the server's own text. It is empty when nothing answered. */
  constructor(kind: Problem, answer?: unknown) {
    super(typeof answer === 'string' ? answer : String((answer as { error?: unknown } | undefined)?.error ?? ''));
    this.kind = kind;
    this.answer = answer;
  }
}

function parsed(text: string): unknown {
  try {
    return JSON.parse(text);
  } catch {
    return text;
  }
}

async function request<T>(path: string, init: RequestInit): Promise<T> {
  let response: Response;
  try {
    response = await fetch(path, { ...init, cache: 'no-store', credentials: 'omit', redirect: 'error' });
  } catch {
    init.signal?.throwIfAborted();
    throw new LegacyError('off');
  }
  if (response.ok) return response.json();
  if (response.status === 503) throw new LegacyError('off');
  throw new LegacyError(response.status === 409 ? 'refused' : 'failed', parsed(await response.text()));
}

export const readLegacy = <T>(path: string, signal?: AbortSignal) => request<T>(path, { signal });

export const changeLegacy = <T>(path: string, body: object = {}, signal?: AbortSignal) => request<T>(path, {
  method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body), signal,
});
