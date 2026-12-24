import assert from 'node:assert/strict';
import { randomBytes } from 'node:crypto';
import { once } from 'node:events';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { join } from 'node:path';
import { buffer } from 'node:stream/consumers';
import { setTimeout as delay } from 'node:timers/promises';

const upload = 'logs/upload';
const target = 'web-settings/upload/target';
const features = ['read_upload_target', 'update_upload_target', 'test_upload_target',
  'preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload'];
const route = '00000011--0000000002';
const first = route + '--0';
const last = route + '--2';
const device = '0123456789abcdef';
const key = () => randomBytes(8).toString('hex');
const camera = Buffer.alloc(65537, 0xa5);
const originals = [first + '/qcamera.ts', first + '/rlog.zst'];
const logOnly = last + '/rlog.bz2';

// Shared with the signed boot rehearsal, which supplies its own device paths.
export { checkTransfer, features, finished, key, listen, target, upload };

function prepare(root) {
  writeFileSync(join(root, 'params/d/DongleId'), device);
  writeFileSync(join(root, 'params/d/CarName'), 'MOCK');
  for (const [segment, files] of [
    [first, { 'qcamera.ts': camera, 'qcamera.mp4': 'browser', 'rlog.zst': 'original', 'rlog.bz2': 'older',
      'qlog.zst': 'quick', 'fcamera.hevc': 'front', 'dcamera.hevc': 'driver' }],
    [route + '--1', { 'qcamera.ts': 'missing log' }],
    [last, { 'rlog.bz2': 'only' }],
  ]) {
    const dir = join(root, 'realdata', segment);
    mkdirSync(dir, { recursive: true });
    for (const [name, data] of Object.entries(files)) writeFileSync(join(dir, name), data);
  }
}

async function listen(receiver) {
  let token;
  const server = createServer(async (req, res) => {
    const body = await buffer(req);
    const path = req.method + ' ' + req.url;
    const { authorization, 'content-type': type, 'content-length': length, 'x-file-size': size } = req.headers;
    if (path === 'POST /notify') {
      assert.equal(authorization, undefined);
      receiver.notifications.push(JSON.parse(body).content);
      res.writeHead(receiver.failNotice ? 503 : 204);
      return res.end();
    }
    receiver.calls.push({ path, body, type, length, size, authorized: authorization === 'Bearer ' + token });
    const reply = (data, status = 200) => {
      res.writeHead(status, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify(data));
    };
    if (path === 'GET /api/v1/health') return reply({ ok: true });
    if (path === 'POST /api/v1/session') {
      token = key();
      return reply({ ok: true, token });
    }
    if (path === 'POST /api/v1/complete') return reply({ ok: receiver.complete }, receiver.complete ? 200 : 503);
    if (req.method !== 'PUT') return reply({ ok: false }, 404);
    const wrongSize = receiver.reject && path.endsWith(receiver.reject);
    const acknowledge = () => reply({ ok: true, size: wrongSize ? body.length - 1 : body.length });
    if (receiver.hold) {
      receiver.hold = false;
      receiver.release = acknowledge;
    } else acknowledge();
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  receiver.origin = 'http://127.0.0.1:' + server.address().port;
  return server;
}

function checkSession(call, purpose, expectedDevice = device) {
  assert.equal(call.path, 'POST /api/v1/session');
  const payload = JSON.parse(call.body);
  assert.equal(payload.deviceId, expectedDevice);
  assert.equal(payload.purpose, purpose);
}

function checkTransfer(root, receiver, files, expectedDevice = device) {
  const [session, ...requests] = receiver.calls.splice(0);
  checkSession(session, 'dashcam', expectedDevice);
  assert.ok(requests.every(request => request.authorized));
  const complete = requests.pop();
  assert.equal(complete.path, 'POST /api/v1/complete');
  const prefix = 'PUT /api/v1/upload/' + expectedDevice + '/';
  assert.deepEqual(requests.map(request => request.path).sort(), files.map(file => prefix + file).sort());
  for (const { path, body, type, length, size } of requests) {
    assert.equal(type, 'application/octet-stream');
    assert.equal(length, String(body.length));
    assert.equal(size, length);
    assert.deepEqual(body, readFileSync(join(root, 'realdata', path.slice(prefix.length))));
  }
  return JSON.parse(complete.body);
}

async function waitFor(read) {
  for (let i = 0; i < 200; i++) {
    const value = await read();
    if (value) return value;
    await delay(25);
  }
  assert.fail('Timed out waiting for upload');
}

async function finished(api, { job_id }) {
  return waitFor(async () => {
    const detail = await api(upload + '/' + job_id);
    return ['succeeded', 'failed', 'partial_failure', 'canceled', 'interrupted'].includes(detail.job.status) && detail;
  });
}

async function exercise(root, api, receiver, other) {
  const enabled = (await api('capabilities')).supported_features;
  for (const name of features) assert.ok(enabled.includes(name), name);
  const initial = await api(target);
  const address = receiver.origin;
  const saved = await api(target, 'PATCH', { address, revision: initial.revision });
  assert.equal(saved.origin, address);
  assert.equal(saved.stored, true);
  await api(target, 'PATCH', { address: other.origin, revision: initial.revision }, 409);
  await api('web-settings/upload/test', 'POST', {}, 204);
  assert.equal(receiver.calls.length, 2);
  const [health, session] = receiver.calls.splice(0);
  assert.equal(health.path, 'GET /api/v1/health');
  checkSession(session, 'test');

  const { revision } = await api('logs/routes/' + route + '/segments');
  const all = { route, revision, all: true, ids: [], include_all: false };
  const one = { ...all, all: false, ids: ['0'] };
  const preview = selection => api(upload + '/preview', 'POST', selection);
  const start = (selection, stamp, status = 202) => api(upload, 'POST', { selection, stamp, key: key() }, status);
  const plan = await preview(all);
  assert.equal(plan.target, address);
  assert.deepEqual(plan.file_counts, { qcamera: 1, rlog: 2, other: 0 });
  assert.deepEqual(plan.segments, [
    { segment: first, files: 2, bytes: camera.length + 8, names: ['qcamera.ts', 'rlog.zst'] },
    { segment: route + '--1', files: 0, bytes: 0, names: [] },
    { segment: last, files: 1, bytes: 4, names: ['rlog.bz2'] },
  ]);
  const recent = await preview({ recent: 2, include_all: false });
  assert.deepEqual(recent.segments, [plan.segments[2], plan.segments[0]]);
  assert.deepEqual(recent.file_counts, plan.file_counts);
  const expanded = await preview({ ...one, include_all: true });
  assert.equal(expanded.segments[0].files, 7);
  assert.deepEqual(expanded.file_counts, { qcamera: 2, rlog: 2, other: 3 });
  await api(upload + '/preview', 'POST', { ...one, recent: 2 }, 400);
  assert.equal(receiver.calls.length, 0);

  // Hold a real PUT open while canceling a different job in the queue.
  receiver.hold = true;
  const active = await start(one, (await preview(one)).stamp);
  await waitFor(() => receiver.release);
  const next = { ...one, ids: ['2'] };
  const queued = await start(next, (await preview(next)).stamp);
  assert.equal(queued.status, 'queued');
  assert.equal((await api(upload + '/' + queued.job_id)).bytes_per_second, undefined);
  await waitFor(async () => {
    const progress = await api(upload + '/' + active.job_id);
    assert.equal(progress.job.status, 'running');
    assert.equal(progress.bytes, camera.length);
    return Number.isSafeInteger(progress.bytes_per_second) && progress.bytes_per_second >= 0;
  });
  await api('jobs/' + queued.job_id + '/cancel', 'POST', undefined, 202);
  assert.equal((await finished(api, queued)).job.status, 'canceled');
  receiver.release();
  const sent = await finished(api, active);
  assert.equal(sent.job.status, 'succeeded');
  assert.equal(sent.bytes, camera.length + 8);
  assert.equal(sent.total_bytes, sent.bytes);
  assert.equal(sent.bytes_per_second, undefined);
  assert.equal(sent.completed, false);
  assert.equal(sent.notified, true);
  assert.equal(checkTransfer(root, receiver, originals).uploaded, 1);

  // Cancellation after the first PUT started must stop the next file and completion.
  receiver.release = undefined;
  receiver.hold = true;
  const running = await start(one, (await preview(one)).stamp);
  await waitFor(() => receiver.release);
  await api('jobs/' + running.job_id + '/cancel', 'POST', undefined, 202);
  receiver.release();
  const canceled = await finished(api, running);
  assert.equal(canceled.job.status, 'canceled');
  assert.equal(canceled.job.succeeded, 0);
  assert.equal(canceled.retryable, true);
  assert.equal(canceled.bytes_per_second, undefined);
  assert.equal(canceled.share_text, undefined);
  assert.equal(receiver.calls.length, 2);
  assert.ok(receiver.calls[1].path.startsWith('PUT '));
  receiver.calls.length = 0;

  // HTTP 200 with the wrong byte count is tried once more and must leave just that segment retryable.
  receiver.complete = true;
  receiver.failNotice = true;
  receiver.reject = logOnly;
  const partial = await finished(api, await start(all, plan.stamp));
  assert.equal(partial.job.status, 'partial_failure');
  assert.equal(partial.job.total, 2);
  assert.equal(partial.job.succeeded, 1);
  assert.equal(partial.job.failed, 1);
  assert.deepEqual(partial.failed, [last]);
  assert.equal(partial.retryable, true);
  assert.equal(partial.completed, true);
  assert.equal(partial.notified, false);
  const result = checkTransfer(root, receiver, [...originals, logOnly, logOnly]);
  assert.equal(result.uploaded, 1);
  assert.equal(result.total, 2);

  // Old previews expire on target changes. Explicit retry keeps its approved destination.
  await api(target, 'PATCH', { address: other.origin, revision: saved.revision });
  await start(all, plan.stamp, 409);
  receiver.reject = undefined;
  const source = upload + '/' + partial.job.job_id;
  const request = { key: key() };
  const retry = await api(source + '/retry', 'POST', request, 202);
  assert.equal((await api(source + '/retry', 'POST', request, 202)).job_id, retry.job_id);
  await api(source + '/retry', 'POST', { key: key() }, 409);
  assert.equal((await api(source)).retryable, false);
  const done = await finished(api, retry);
  assert.equal(done.job.status, 'succeeded');
  assert.equal(done.target, address);
  assert.equal(done.completed, true);
  assert.equal(done.notified, false);
  assert.deepEqual(receiver.notifications, [sent, partial, done].map(item => item.share_text));
  const base = address + '/routes/MOCK%20' + device + '/';
  const lines = partial.share_text.split('\n');
  assert.equal(lines[0], '# Carrot Dashcam Upload');
  assert.match(lines[2], /^- Time: \d{4}-\d\d-\d\d \d\d:\d\d:\d\d$/);
  assert.equal(lines[3], '- Path: ' + base);
  assert.deepEqual(lines.slice(-3), ['### Result', `- [${first} OK · Open](${base}${first})`, `- ${last} FAILED`]);
  assert.equal(done.total_bytes, 4);
  assert.equal(checkTransfer(root, receiver, [logOnly]).uploaded, 1);
  assert.deepEqual(other.calls, []);
}

export async function verifyUpload(root, host) {
  prepare(root);
  await host('read', async api => {
    const enabled = (await api('capabilities')).supported_features;
    for (const name of features) assert.ok(!enabled.includes(name), name);
    await api(upload + '/preview', 'POST', { recent: 2, include_all: false }, 503);
  });
  const receiver = { calls: [], notifications: [], complete: false };
  const other = { calls: [] };
  const servers = [];
  try {
    for (const state of [receiver, other]) servers.push(await listen(state));
    writeFileSync(join(root, 'upload-notice-port'), new URL(receiver.origin).port);
    await host('full', api => exercise(root, api, receiver, other));
  } finally {
    for (const server of servers) {
      server.close();
      server.closeAllConnections();
    }
  }
}
