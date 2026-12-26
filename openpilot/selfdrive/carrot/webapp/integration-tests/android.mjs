// Run the installed client's actual decisions against the isolated HTTP host.
import assert from 'node:assert/strict';
import { execFile, spawn } from 'node:child_process';
import { createHash, randomBytes } from 'node:crypto';
import { once } from 'node:events';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { delimiter, join } from 'node:path';
import { json } from 'node:stream/consumers';
import { fileURLToPath } from 'node:url';
import { promisify } from 'node:util';
import { createBridge } from '../../../../../tools/carrot_assistant/bridge.mjs';
import { roleKey, sessionKey } from '../web/apps/web/src/device/assistant/session.ts';

const app = fileURLToPath(new URL('../../../../../tools/carrot_android/src/me/shind0/carrotweb/', import.meta.url));
const previous = 'http://10.225.84.19:7000';
const next = new URL('http://192.168.0.178:7000');
const sha = bytes => createHash('sha256').update(bytes).digest('hex');

// The remaining parts of these classes require Android UI services. Take the JVM-compatible
// methods verbatim. Changing a boundary requires reviewing the test against the new client.
function section(file, start, end) {
  const text = readFileSync(join(app, file + '.java'), 'utf8');
  const from = text.indexOf(start);
  const to = text.indexOf(end, from + 1);
  assert.ok(from >= 0 && to > from, 'Review Android source boundary in ' + file + ': ' + start);
  return text.slice(from, to);
}

export async function compileAndroid(dir) {
  const methods = [
    section('VoiceWelcome', 'static boolean verifiedUpdate(', 'void greet('),
    section('WebFiles', 'static final int PICK', 'interface Current'),
    section('WebFiles', 'static byte[] fetch(', 'void navigate()'),
    section('ConnectionRecovery', 'static final String SESSION', 'private final Context'),
    section('ConnectionRecovery', 'static String key(', 'static void remember('),
    section('ConnectionRecovery', 'private static final class Candidate', 'private void check()'),
    section('ConnectionRecovery', 'private static final class HttpFailure', 'private JSONObject post('),
  ];
  const source = readFileSync(new URL('./android/InstalledApp.java', import.meta.url), 'utf8')
    .replace('// @android-methods', () => methods.join('\n'))
    .replace('// @android-name', () => section('MainActivity', 'String name = UiText.get(', 'final Device device ='));
  const runner = join(dir, 'InstalledApp.java');
  const jar = process.env.CARROT_ANDROID_JSON_JAR || '/usr/share/java/com.android.json.jar';
  writeFileSync(runner, source);
  await promisify(execFile)('javac', ['-encoding', 'UTF-8', '-cp', jar, '-d', dir, runner,
    ...['DiscoveryPolicy', 'DeviceProbe', 'ConnectionPolicy', 'UiText'].map(name => join(app, name + '.java'))]);
  return async function check(base, mode, input = {}) {
    const proc = spawn('java', ['-Djdk.httpclient.allowRestrictedHeaders=host', '-cp', dir + delimiter + jar,
      'me.shind0.carrotweb.InstalledApp', base, mode, next.hostname], { stdio: ['pipe', 'ignore', 'inherit'], timeout: 30000 });
    const closed = once(proc, 'close');
    proc.stdin.end(JSON.stringify(input));
    assert.equal((await closed)[0], 0, 'Android ' + mode);
  };
}

export async function discover(base, check) {
  await check(base, 'discover');
  const page = await fetch(base + '/', { redirect: 'error' });
  const html = await page.text();
  assert.ok(Buffer.byteLength(html) <= 65536);
  const manifest = html.match(/<script id="carrotAssetManifest" type="application\/json">([^<]+)<\/script>/);
  assert.ok(manifest);
  const { schemaVersion, assets } = JSON.parse(manifest[1]);
  assert.equal(schemaVersion, 1);
  const initial = [...html.matchAll(/(?:src|href)="\/(assets\/[^"]+\.(?:js|css))"/g)].map(m => m[1]);
  assert.ok(initial.some(path => path.endsWith('.js')) && initial.some(path => path.endsWith('.css')));
  assert.deepEqual(assets.map(asset => asset.path).sort(), [...new Set(initial)].sort());
  for (const asset of assets) {
    const response = await fetch(base + '/' + asset.path, { redirect: 'error' });
    assert.equal(response.status, 200);
    assert.equal(sha(Buffer.from(await response.arrayBuffer())), asset.hash);
  }
  const capability = await fetch(base + '/api/carrot_navi/capabilities', { redirect: 'error' });
  assert.equal((await capability.json()).connected, false);
  for (const query of ['names=CarName,DeviceType', 'names=CarName&names=private', 'names=private']) {
    assert.equal((await fetch(base + '/api/params_bulk?' + query)).status, 404);
  }
}

export async function restoreAndroid(root, runHost, check) {
  let account;
  const bridge = createBridge({ isAccountLinked: id => id === account });
  const { browser_token } = bridge.create(previous, new URL(previous).host);
  const code = bridge.browser(browser_token, previous, 'account_code');
  account = bridge.claimAccountCode(code.account_code).id;
  const relay = createServer(async (request, response) => {
    try {
      const op = /^\/bridge\/(inspect|relocate)$/.exec(request.url)?.[1];
      assert.ok(request.method === 'POST' && op);
      assert.ok(request.headers.authorization === 'Bearer ' + browser_token);
      const result = bridge.browser(browser_token, request.headers.origin, op, await json(request));
      response.writeHead(200, { 'Content-Type': 'application/json' }).end(JSON.stringify(result));
    } catch (error) {
      response.writeHead(error.status ?? 400).end('{}');
    }
  });
  relay.listen(0, '127.0.0.1');
  await once(relay, 'listening');
  try {
    const port = relay.address().port;
    writeFileSync(join(root, 'assistant-port'), String(port));
    writeFileSync(join(root, 'android-authority'), next.host);
    mkdirSync(join(root, 'assistant-runtime'));
    const saved = { [sessionKey]: JSON.stringify({ browser_token, expires_at: null, connected: true, account_linked: true }) };
    for (const role of ['settings', 'tools', 'drive']) {
      const token = randomBytes(32).toString('base64url');
      saved[roleKey(role)] = token;
      const file = role === 'settings' ? 'assistant_grants.json' : 'assistant_' + role + '_grants.json';
      writeFileSync(join(root, 'data/state', file), JSON.stringify({ version: 1, grants: { [sha(token)]: previous } }));
    }
    await runHost((_, url) => check(url, 'restore', { relay: 'http://127.0.0.1:' + port, previous, next: next.origin, saved }));
    assert.ok(bridge.browser(browser_token, next.origin, 'inspect').account_linked);
    assert.throws(() => bridge.browser(browser_token, previous, 'inspect'), { status: 403 });
    console.log('Android recovery passed, cancellation, retry, account and three role readbacks');
  } finally {
    relay.close();
  }
}
