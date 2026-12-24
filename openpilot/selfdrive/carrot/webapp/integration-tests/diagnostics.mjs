import assert from 'node:assert/strict';
import { once } from 'node:events';
import { existsSync, mkdirSync, readFileSync, rmdirSync, statSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { join } from 'node:path';
import { buffer } from 'node:stream/consumers';

const consolePath = 'diagnostics/console';
const tmux = 'diagnostics/tmux';
const clock = 'diagnostics/clock';
const commands = ['git_status', 'git_branch', 'git_log', 'git_diff', 'uptime', 'disk', 'memory'];
const controls = ['run_diagnostic', 'capture_tmux', 'save_tmux', 'download_tmux', 'send_tmux', 'read_clock', 'sync_clock'];
const start = 1750000000000;
const token = 'fixture-session-token';

async function checkReport(api) {
  const report = await api('diagnostics/report');
  assert.match(report.content, /^version: 1\.2\.3$/m);
  assert.match(report.content, /^branch: fixture-branch$/m);
  assert.doesNotMatch(JSON.stringify(report), /0123456789abcdef|private-serial|fixture-private|tmux-only|console-only/);
}

async function checkClock(api, dir) {
  const epoch = join(dir, 'epoch_ms');
  const local = join(dir, 'localtime');
  const initial = { epoch_ms: start, threshold_sec: 10, timezone_changed: false, time_changed: false, failed_step: null };
  const sync = (delta, timezone, status) => api(clock, 'POST', { epoch_ms: start + delta, timezone }, status);
  function snapshot(file) {
    const { ino, mtimeNs } = statSync(file, { bigint: true });
    return { ino, mtimeNs, content: readFileSync(file, 'utf8') };
  }
  const before = snapshot(epoch);
  assert.deepEqual(await api(clock), initial);
  await sync(60000, '../UTC', 400);
  assert.ok(!existsSync(local));
  assert.deepEqual(await sync(10000, 'UTC'), { ...initial, timezone_changed: true });
  const utc = snapshot(local);
  assert.equal(utc.content, 'TZifexample');
  assert.deepEqual(await sync(-10000, 'UTC'), initial);
  assert.deepEqual(snapshot(epoch), before);
  assert.deepEqual(snapshot(local), utc);

  mkdirSync(local + '.tmp');
  assert.deepEqual(await sync(60000, 'Asia/Seoul'), { ...initial, failed_step: 'timezone' });
  assert.deepEqual(snapshot(local), utc);
  assert.deepEqual(snapshot(epoch), before);
  rmdirSync(local + '.tmp');

  // Block only the final clock write. A completed zone change must remain visible.
  mkdirSync(epoch + '.tmp');
  assert.deepEqual(await sync(60000, 'Asia/Seoul'), { ...initial, timezone_changed: true, failed_step: 'clock' });
  assert.equal(snapshot(local).content, 'TZifseoul');
  assert.deepEqual(snapshot(epoch), before);
  rmdirSync(epoch + '.tmp');
  const adjusted = { ...initial, epoch_ms: start + 60000 };
  assert.deepEqual(await sync(60000, 'Asia/Seoul'), { ...adjusted, time_changed: true });
  assert.equal(Number(readFileSync(epoch, 'utf8')), adjusted.epoch_ms);
  assert.deepEqual(await api(clock), adjusted);
}

async function checkTransfer(calls, content) {
  assert.deepEqual(calls.map(call => call.route), ['POST /api/v1/session', 'POST /api/v1/tmux/upload']);
  const [session, upload] = calls.splice(0);
  assert.equal(session.headers.authorization, undefined);
  const data = JSON.parse(session.body);
  assert.match(data.deviceId, /^web-[0-9a-f]{32}$/);
  assert.deepEqual(data, { purpose: 'tmux', tmux_why: 'tmux_send', deviceId: data.deviceId });
  assert.equal(upload.headers.authorization, 'Bearer ' + token);
  const form = await new Response(upload.body, { headers: { 'Content-Type': upload.headers['content-type'] } }).formData();
  assert.deepEqual([...form.keys()], ['files[0]']);
  const file = form.get('files[0]');
  assert.equal(file.name, 'tmux.log');
  assert.equal(file.type, 'text/plain');
  assert.deepEqual(Buffer.from(await file.arrayBuffer()), Buffer.from(content));
}

async function checkDownload(url, content) {
  for (const path of ['/api/v1/diagnostics/tmux/download', '/download/tmux.log']) {
    const response = await fetch(url + path, { redirect: 'error', signal: AbortSignal.timeout(5000) });
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('content-type'), 'application/octet-stream');
    assert.equal(response.headers.get('content-disposition'), 'attachment; filename="tmux.log"');
    assert.equal(response.headers.get('content-length'), String(Buffer.byteLength(content)));
    assert.equal(response.headers.get('cache-control'), 'no-store');
    assert.deepEqual(Buffer.from(await response.arrayBuffer()), Buffer.from(content));
  }
}

async function checkTmux(api, url, dir) {
  const calls = [];
  let receiptSize;
  const server = createServer(async (req, res) => {
    const route = req.method + ' ' + req.url;
    calls.push({ route, headers: req.headers, body: await buffer(req) });
    const session = route === 'POST /api/v1/session';
    res.writeHead(session || route === 'POST /api/v1/tmux/upload' ? 200 : 404, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify(session ? { ok: true, token } : { ok: true, files: 1, size: receiptSize }));
  });
  try {
    server.listen(0, '127.0.0.1');
    await once(server, 'listening');
    const address = 'http://127.0.0.1:' + server.address().port;
    const target = 'web-settings/upload/target';
    const { revision } = await api(target);
    await api(target, 'PATCH', { address, revision });
    const source = join(dir, 'tmux.txt');
    const saved = join(dir, 'tmux.log');
    const capture = async label => {
      writeFileSync(source, label + ' 진단\ntoken=fixture-private\n');
      const preview = await api(tmux, 'POST');
      assert.equal(preview.target, address);
      assert.ok(preview.content.includes(label + ' 진단'));
      assert.doesNotMatch(JSON.stringify(preview), /fixture-private/);
      assert.ok(typeof preview.ticket === 'string' && preview.ticket.length > 0);
      return preview;
    };
    const save = (ticket, status) => api(tmux + '/save', 'POST', { ticket }, status);
    const send = (ticket, status) => api(tmux + '/send', 'POST', { ticket }, status);
    const old = await capture('old');
    const plan = await capture('approved');
    assert.notEqual(plan.ticket, old.ticket);
    await save(old.ticket, 409);
    await send(old.ticket, 409);
    await api(tmux + '/send', 'POST', { ticket: plan.ticket, content: 'replacement' }, 400);
    assert.ok(!existsSync(saved));
    await api(tmux + '/download', 'GET', undefined, 404);
    const denied = await fetch(url + '/download/tmux.log', { headers: { Origin: 'https://other.invalid' } });
    assert.equal(denied.status, 403);

    // Even if the pane changes, only the approved redacted bytes may leave it.
    writeFileSync(source, 'unapproved');
    const bytes = Buffer.byteLength(plan.content);
    assert.deepEqual(await save(plan.ticket), { sent: false, bytes });
    assert.equal(readFileSync(saved, 'utf8'), plan.content);
    await checkDownload(url, plan.content);
    assert.deepEqual(calls, []);
    receiptSize = bytes;
    assert.deepEqual(await send(plan.ticket), { sent: true, bytes });
    await send(plan.ticket, 409);
    await checkTransfer(calls, plan.content);

    // HTTP success alone cannot confirm an upload with a mismatched byte count.
    const rejected = await capture('declined-pane');
    await checkDownload(url, plan.content);
    receiptSize = Buffer.byteLength(rejected.content) + 1;
    const failure = await send(rejected.ticket, 502);
    assert.doesNotMatch(JSON.stringify(failure), /fixture-private|fixture-session-token|declined-pane/);
    await checkTransfer(calls, rejected.content);
    await send(rejected.ticket, 409);

    // Even a new path at the same origin needs a fresh preview.
    const changed = await capture('stale-endpoint');
    await api(target, 'PATCH', { address: address + '/different', revision: (await api(target)).revision });
    await send(changed.ticket, 409);
    // Legacy writers can leave unfiltered output. A download must never rewrite it.
    const legacy = 'older log\ntoken=fixture-private\n';
    writeFileSync(saved, legacy);
    await checkDownload(url, 'older log\n[redacted]\n');
    assert.equal(readFileSync(saved, 'utf8'), legacy);
    for (const invalid of ['  ', Buffer.from([0xff]), Buffer.alloc(256 * 1024 + 1, 'x')]) {
      writeFileSync(saved, invalid);
      await api(tmux + '/download', 'GET', undefined, 503);
    }
    assert.deepEqual(calls, []);
    const { jobs } = await api('jobs');
    const diagnostics = jobs.filter(job => job.kind === 'diagnostics');
    assert.deepEqual(diagnostics.map(job => [job.status, job.succeeded, job.cancelable]), [
      ['interrupted', 0, false], ['succeeded', 1, false],
    ]);
    assert.doesNotMatch(JSON.stringify(diagnostics), /fixture-|approved|declined-pane|127\.0\.0\.1/);
  } finally {
    server.close();
    server.closeAllConnections();
  }
}

export async function verifyDiagnostics(root, host) {
  const dir = join(root, 'diagnostics');
  mkdirSync(join(dir, 'zoneinfo/Asia'), { recursive: true });
  writeFileSync(join(dir, 'zoneinfo/UTC'), 'TZifexample');
  writeFileSync(join(dir, 'zoneinfo/Asia/Seoul'), 'TZifseoul');
  writeFileSync(join(dir, 'epoch_ms'), String(start));
  writeFileSync(join(dir, 'tmux.txt'), 'tmux-only');
  for (const command of commands) writeFileSync(join(dir, command + '.txt'), 'console-only ' + command + '\ntoken=fixture-private\n');
  for (const [key, value] of Object.entries({
    Version: '1.2.3', GitBranch: 'fixture-branch', DongleId: '0123456789abcdef', HardwareSerial: 'private-serial',
  })) writeFileSync(join(root, 'params/d', key), value);

  await host('read', async api => {
    const features = (await api('capabilities')).supported_features;
    assert.ok(features.includes('diagnostic_report'));
    for (const name of controls) assert.ok(!features.includes(name), name);
    await checkReport(api);
    await api(consolePath, 'POST', { command: 'uptime' }, 503);
    await api(tmux, 'POST', undefined, 503);
    await api(tmux + '/download', 'GET', undefined, 503);
    await api(clock, 'GET', undefined, 503);
    await api(clock, 'POST', { epoch_ms: start + 60000, timezone: 'UTC' }, 503);
  });
  await host('full', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['diagnostic_report', ...controls]) assert.ok(features.includes(name), name);
    await checkReport(api);
    for (const bad of [{ command: 'unknown' }, { command: 'disk', args: ['extra'] }])
      await api(consolePath, 'POST', bad, 400);
    for (const command of commands) {
      const result = await api(consolePath, 'POST', { command });
      assert.ok(result.content.includes('console-only ' + command));
      assert.doesNotMatch(JSON.stringify(result), /fixture-private/);
    }
    await checkTmux(api, url, dir);
    await checkClock(api, dir);
  });
}
