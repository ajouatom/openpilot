import assert from 'node:assert/strict';
import { once } from 'node:events';
import { mkdirSync } from 'node:fs';
import { createConnection } from 'node:net';
import { join } from 'node:path';
import { setTimeout as wait } from 'node:timers/promises';

const stream = '/api/v1/support/stream';
const start = { type: 'start', ttl_seconds: 1800, command_timeout_seconds: 30, permission_mode: 'approve_each', note: '점검' };
const request = action => ({ type: 'request', action });
const auth = pin => ({ type: 'auth', pin });
const guestPath = session => '/ws/support_terminal/' + session.session_id;
const get = (url, headers) => fetch(url, { headers, redirect: 'error', signal: AbortSignal.timeout(5000) });

async function until(label, check) {
  for (let i = 0; i < 200; i++) {
    const result = await check();
    if (result) return result;
    await wait(15);
  }
  assert.fail('Timed out waiting for ' + label);
}

async function connect(base, path) {
  const socket = new WebSocket(base.replace('http:', 'ws:') + path, { headers: { Origin: base } });
  const messages = [];
  socket.onmessage = ({ data }) => messages.push(data);
  await once(socket, 'open', { signal: AbortSignal.timeout(5000) });
  const send = command => socket.send(JSON.stringify(command));
  const next = (type, matches = () => true) => until(type, () => {
    while (messages.length) {
      const data = messages.shift();
      if (path === '/api/v1/terminal/stream' && typeof data !== 'string') continue;
      assert.equal(typeof data, 'string');
      const event = JSON.parse(data);
      if (path === '/api/v1/terminal/stream' && event.type === 'path') continue;
      if (event.type === type && matches(event)) return event;
      // Owner snapshots may arrive between responses. Never skip guest events.
      assert.ok(path === stream && event.type === 'active', 'Unexpected ' + event.type + ' waiting for ' + type);
    }
    assert.notEqual(socket.readyState, WebSocket.CLOSED, 'Disconnected waiting for ' + type);
  });
  return {
    send, next, close: () => socket.close(),
    closed: () => until('socket close', () => socket.readyState === WebSocket.CLOSED),
    async denied(command, code) {
      send(command);
      assert.deepEqual(await next('error'), { type: 'error', code });
    },
  };
}

async function begin(owner, base, mode = 'approve_each') {
  owner.send({ ...start, permission_mode: mode });
  const session = await owner.next('active', event => 'pin' in event);
  assert.match(session.session_id, /^[0-9a-f]{32}$/);
  assert.ok(typeof session.pin === 'string' && /^\d{6}$/.test(session.pin));
  const { origin } = new URL(session.guest_url);
  assert.match(origin, /^http:\/\/127\.0\.0\.1:\d+$/);
  assert.notEqual(origin, base);
  assert.equal(session.guest_url, origin + '/support/terminal/' + session.session_id);
  assert.equal(session.permission_mode, mode);
  assert.equal(session.command_timeout_seconds, start.command_timeout_seconds);
  assert.equal(session.note, start.note);
  assert.ok(session.expires_in > 0 && session.expires_in <= start.ttl_seconds);
  assert.equal(session.guest_count, 0);
  assert.deepEqual(session.pending, []);
  return { ...session, origin };
}

async function joinGuest(session, control = true) {
  const guest = await connect(session.origin, guestPath(session));
  guest.send(auth(session.pin));
  const ready = await guest.next('ready');
  assert.equal(ready.permission_mode, session.permission_mode);
  assert.equal(ready.control_granted, control);
  assert.ok(ready.expires_in > 0 && ready.expires_in <= session.expires_in);
  return guest;
}

async function listenerClosed(session) {
  const { hostname, port } = new URL(session.origin);
  await until('guest listener shutdown', async () => {
    const socket = createConnection({ host: hostname, port: Number(port) });
    try {
      await once(socket, 'connect', { signal: AbortSignal.timeout(5000) });
    } catch (error) {
      if (error.code === 'ECONNREFUSED') return true;
      throw error;
    } finally {
      socket.destroy();
    }
  });
}

async function stop(owner, session, guest) {
  owner.send({ type: 'stop', session_id: session.session_id });
  await owner.next('idle');
  if (guest) {
    assert.deepEqual(await guest.next('closed'), { type: 'closed', reason: 'stopped' });
    await guest.closed();
  }
  await listenerClosed(session);
}

async function checkIsolation(session, base) {
  const { origin, guest_url } = session;
  const root = await fetch(origin, { redirect: 'manual', signal: AbortSignal.timeout(5000) });
  assert.equal(root.status, 307);
  assert.ok(root.headers.get('location') === new URL(guest_url).pathname);
  assert.equal(root.headers.get('cache-control'), 'no-store');
  assert.equal(root.headers.get('referrer-policy'), 'no-referrer');
  assert.equal(root.headers.get('set-cookie'), null);
  assert.equal(await root.text(), '');
  for (const [url, headers, status] of [
    [origin + '/?pin=123456', {}, 400],
    [origin, { Origin: base }, 403],
    [origin, { 'Sec-Fetch-Site': 'cross-site' }, 403],
    [base + new URL(guest_url).pathname, {}, 404],
  ]) {
    const denied = await get(url, headers);
    assert.equal(denied.status, status);
    assert.equal(denied.headers.get('location'), null);
    assert.ok(!(await denied.text()).includes(session.session_id));
  }
  const page = await get(guest_url);
  assert.equal(page.status, 200);
  assert.match(page.headers.get('content-type'), /^text\/html/);
  assert.equal(page.headers.get('cache-control'), 'no-store');
  const html = await page.text();
  assert.ok(!html.includes(session.pin));
  for (const [tag, type] of [['script', 'javascript'], ['link', 'css']]) {
    const asset = html.match(new RegExp('<' + tag + ' [^>]*(?:src|href)="(/assets/[^"]+)"'))?.[1];
    assert.ok(asset, tag);
    const response = await get(origin + asset);
    assert.equal(response.status, 200);
    assert.ok(response.headers.get('content-type').includes(type));
    assert.ok((await response.arrayBuffer()).byteLength);
    if (tag === 'script') {
      assert.equal((await get(base + asset)).status, 404);
      assert.equal((await get(base + '/support-terminal-assets/' + asset.split('/').at(-1))).status, 404);
    }
  }
  for (const path of ['/terminal', '/api/v1/capabilities', '/api/v1/terminal/stream', stream,
    '/support/terminal/' + '0'.repeat(32)]) {
    assert.equal((await get(origin + path, { Origin: origin })).status, 404, path);
  }
  for (const headers of [{}, { Origin: base }]) {
    assert.equal((await get(origin + guestPath(session), headers)).status, 403);
  }
  assert.equal((await get(base + stream, { Origin: origin })).status, 403);
  const outsider = await connect(origin, guestPath(session));
  await outsider.denied(request('status'), 'forbidden');
  outsider.close();
}

async function approvals(owner, session, base) {
  const { session_id } = session;
  const terminal = await connect(base, '/api/v1/terminal/stream');
  terminal.send({ type: 'attach', cols: 103, rows: 32 });
  await terminal.next('ready');
  const guest = await joinGuest(session);
  await guest.denied(auth(session.pin), 'conflict');
  async function pending(action) {
    guest.send(request(action));
    const { request_id, action: pendingAction, expires_in } = await guest.next('pending');
    assert.match(request_id, /^[0-9a-f]{32}$/);
    assert.equal(pendingAction, action);
    assert.ok(expires_in > 0 && expires_in <= session.command_timeout_seconds);
    const state = await owner.next('active', event => event.pending.some(item => item.request_id === request_id));
    assert.equal(state.guest_count, 1);
    assert.ok(!('pin' in state));
    assert.equal(state.pending.length, 1);
    assert.equal(state.pending[0].action, action);
    return { type: 'decide', session_id, request_id, approve: true };
  }
  for (const [action, reading] of [
    ['size', { cols: 103, rows: 32 }], ['status', { alive: true, clients: 1 }], ['status', null],
  ]) {
    const decision = await pending(action);
    await guest.denied(decision, 'invalid');
    await guest.denied(request('status'), 'busy');
    await owner.denied({ ...decision, session_id: '0'.repeat(32) }, 'conflict');
    owner.send({ ...decision, approve: !!reading });
    const result = { type: 'result', request_id: decision.request_id, action, outcome: reading ? 'approved' : 'rejected' };
    if (reading) result.terminal = reading;
    assert.deepEqual(await guest.next('result'), result);
    await owner.denied(decision, 'conflict');
  }
  const abandoned = await pending('size');
  guest.close();
  const left = await owner.next('active', event => event.guest_count === 0);
  assert.deepEqual(left.pending, []);
  await owner.denied(abandoned, 'conflict');
  terminal.send({ type: 'end' });
  await terminal.next('exit');
  terminal.close();
}

async function lockout(session) {
  const wrong = auth(session.pin === '000000' ? '000001' : '000000');
  // Switching sockets must not reset the session's attempt limit.
  for (let i = 1; i <= 5; i++) {
    const guest = await connect(session.origin, guestPath(session));
    await guest.denied(wrong, i < 5 ? 'forbidden' : 'unavailable');
    if (i < 5) guest.close();
    await guest.closed();
  }
  const locked = await connect(session.origin, guestPath(session));
  await locked.denied(auth(session.pin), 'unavailable');
  await locked.closed();
}

async function automatic(owner, session, api) {
  const first = await joinGuest(session);
  const second = await joinGuest(session, false);
  await second.denied(request('size'), 'busy');
  const { alive, clients, cols, rows } = await api('terminal/status');
  assert.equal(alive, false);
  for (const [guest, action] of [[first, 'status'], [second, 'size']]) {
    guest.send(request(action));
    const result = await guest.next('result');
    assert.match(result.request_id, /^[0-9a-f]{32}$/);
    const terminal = action === 'status' ? { alive, clients } : { cols, rows };
    assert.deepEqual(result, { type: 'result', action, request_id: result.request_id, outcome: 'approved', terminal });
    if (guest === first) {
      first.close();
      assert.equal((await second.next('ready')).control_granted, true);
    }
  }
  await second.denied(request('input'), 'invalid');
  await stop(owner, session, second);
  assert.equal((await api('terminal/status')).alive, false);
}

export async function verifySupport(root, host, browser) {
  mkdirSync(join(root, 'terminal'));
  await host('read', async api => {
    assert.ok(!(await api('capabilities')).supported_features.includes('support_stream'));
    await api('support/stream', 'GET', undefined, 503);
  });
  let last;
  await host('full', async (api, base) => {
    assert.ok((await api('capabilities')).supported_features.includes('support_stream'));
    for (const headers of [{}, { Origin: 'http://other.invalid' }]) {
      assert.equal((await get(base + stream, headers)).status, 403);
    }
    const starter = await connect(base, stream);
    await starter.next('idle');
    await starter.denied({ ...start, ttl_seconds: 1 }, 'invalid');
    const session = await begin(starter, base);
    await starter.denied(start, 'conflict');
    starter.close();
    await starter.closed();
    const owner = await connect(base, stream);
    const resumed = await owner.next('active');
    assert.equal(resumed.session_id, session.session_id);
    assert.ok(!('pin' in resumed));
    await checkIsolation(session, base);
    await approvals(owner, session, base);
    await lockout(session);
    await stop(owner, session);

    const next = await begin(owner, base, 'allow_all');
    assert.notEqual(next.session_id, session.session_id);
    assert.equal((await get(next.origin + new URL(session.guest_url).pathname)).status, 404);
    await owner.denied({ type: 'stop', session_id: session.session_id }, 'conflict');
    await automatic(owner, next, api);
    owner.close();
    await owner.closed();
    await browser(base);

    // Leave a guest and owner attached across the host's graceful shutdown.
    const finalOwner = await connect(base, stream);
    await finalOwner.next('idle');
    const finalSession = await begin(finalOwner, base);
    last = { owner: finalOwner, session: finalSession, guest: await joinGuest(finalSession) };
  });
  await Promise.all([last.owner.closed(), last.guest.closed(), listenerClosed(last.session)]);
  console.log('Support host passed, isolated guest, PIN lockout, decisions, handoff, stop and shutdown');
}
