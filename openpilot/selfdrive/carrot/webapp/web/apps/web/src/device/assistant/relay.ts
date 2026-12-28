import { apiJson, HttpError, supportsFeature, type AssistantReply, type AssistantRequest } from '@carrot/protocol';
import { roles, validToken } from './session';

const bridge = 'https://carrot-mcp.shind0.synology.me/bridge/';
export const accountAddress = 'https://carrot-mcp.shind0.synology.me/account/mcp';

// Trial hosts have an isolated relay. A private device offers Android migration
// and local dispatch. Its visible browser has internet even on an offline car LAN.
export function phoneRelay(caps: unknown) {
  return !supportsFeature(caps, 'assistant_connection') && supportsFeature(caps, 'assistant_move')
    && roles.every(role => supportsFeature(caps, `assistant_${role}`))
    && location.protocol === 'http:' && location.port === '7000'
    && /^(?:10\.|192\.168\.|172\.(?:1[6-9]|2\d|3[01])\.|169\.254\.)/.test(location.hostname)
    && /^\d+\.\d+\.\d+\.\d+$/.test(location.hostname);
}

type Operation = 'inspect' | 'create' | 'account_code' | 'disconnect' | 'poll' | 'poll_wait'
  | 'ack' | 'settings_ack' | 'tools_ack' | 'drive_ack' | 'speed_read_ack';

export async function remote(operation: Operation, token?: string, body: object = {}, signal?: AbortSignal) {
  if (operation !== 'create' && !validToken(token)) throw new HttpError('invalid');
  const controller = new AbortController();
  const stop = () => controller.abort();
  if (signal?.aborted) stop();
  signal?.addEventListener('abort', stop, { once: true });
  const timeout = setTimeout(stop, 10000);
  try {
    const response = await fetch(bridge + operation, {
      method: 'POST', credentials: 'omit', referrerPolicy: 'no-referrer', redirect: 'error', cache: 'no-store',
      headers: { 'Content-Type': 'application/json', ...(token ? { Authorization: 'Bearer ' + token } : {}) },
      body: JSON.stringify(body), signal: controller.signal,
    });
    if (!response.ok) throw new HttpError('http', response.status);
    const data = await response.json();
    if (!data || typeof data !== 'object' || Array.isArray(data)) throw new HttpError('invalid');
    return data;
  } finally {
    clearTimeout(timeout);
    signal?.removeEventListener('abort', stop);
  }
}

export async function connection(direct: boolean, body: AssistantRequest, signal: AbortSignal): Promise<AssistantReply> {
  if (!direct) return apiJson('post', '/api/v1/assistant/connection', { body, signal, timeoutMs: 15000 });
  if (body.action === 'create') {
    const { browser_token, expires_at } = await remote('create', undefined, { label: location.host }, signal);
    return { status: 'created', browser_token, expires_at };
  }
  if (body.action === 'disconnect') {
    // No role token is included in the account request.
    for (const role of roles) {
      const token = body.credentials?.[role];
      if (!token) continue;
      const reply = await apiJson('post', `/api/v1/assistant/${role}`, {
        body: { action: 'disable', token }, signal,
      });
      if (reply.status !== 'disabled') throw new HttpError('invalid');
    }
  }
  try {
    if (body.action === 'disconnect') {
      const reply = await remote('disconnect', body.browser_token, {}, signal);
      if (reply.disconnected !== true) throw new HttpError('invalid');
      return { status: 'disconnected' };
    }
    if (body.action === 'code') {
      const { account_code, expires_at } = await remote('account_code', body.browser_token, {}, signal);
      return { status: 'code', account_code, expires_at };
    }
    if (body.action !== 'inspect') throw new HttpError('invalid');
    const { connected, account_linked, expires_at, label } = await remote('inspect', body.browser_token, {}, signal);
    if (typeof connected !== 'boolean' || typeof account_linked !== 'boolean') throw new HttpError('invalid');
    if (!connected && !account_linked) return { status: 'pending', label, expires_at };
    if (!connected || expires_at !== null) throw new HttpError('invalid');
    return { status: account_linked ? 'linked' : 'screen', label };
  } catch (error) {
    if (error instanceof HttpError && error.status === 401)
      return { status: body.action === 'disconnect' ? 'disconnected' : 'expired' };
    throw error;
  }
}
